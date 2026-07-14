/*
 * FtpResponder.cpp
 *
 *  Created on: 15 Apr 2017
 *      Authors: David and Christian
 */

#include "FtpResponder.h"

#if SUPPORT_FTP

#include "Socket.h"
#include "Network.h"
#include "NetworkInterface.h"
#include <Platform/Platform.h>

// Parse the "<timeval> <pathname>" argument of an MFMT command (draft-somers-ftp-mfxx).
// timeval is a 14-digit YYYYMMDDHHMMSS stamp, optionally followed by ".sss" fractional seconds which we ignore.
// On success returns a pointer to the pathname portion and sets outTime; returns nullptr if the timeval is malformed.
static const char *_ecv_array _ecv_null ParseFtpTimeval(const char *_ecv_array args, time_t& outTime) noexcept
{
	size_t i = 0;
	while (isDigit(args[i]))
	{
		++i;
	}
	if (i < 14)
	{
		return nullptr;
	}

	auto ReadField = [args](size_t start, size_t len) -> int
	{
		int val = 0;
		for (size_t j = 0; j < len; ++j)
		{
			val = val * 10 + (args[start + j] - '0');
		}
		return val;
	};

	tm timeInfo = {};
	timeInfo.tm_year = ReadField(0, 4) - 1900;
	timeInfo.tm_mon  = ReadField(4, 2) - 1;
	timeInfo.tm_mday = ReadField(6, 2);
	timeInfo.tm_hour = ReadField(8, 2);
	timeInfo.tm_min  = ReadField(10, 2);
	timeInfo.tm_sec  = ReadField(12, 2);
	outTime = mktime(&timeInfo);

	if (args[i] == '.')				// skip optional fractional seconds
	{
		++i;
		while (isDigit(args[i]))
		{
			++i;
		}
	}
	while (args[i] == ' ' || args[i] == '\t')
	{
		++i;
	}
	return (args[i] != 0) ? args + i : nullptr;
}

// Append one RFC 3659 MLSx fact line (used by both MLST and MLSD) to the given buffer.
static void AppendMlsxEntry(OutputBuffer *buf, bool isDirectory, bool isCurrentDir, uint32_t size, time_t modTime, const char *_ecv_array name) noexcept
{
	tm timeInfo;
	gmtime_r(&modTime, &timeInfo);
	if (isDirectory)
	{
		buf->catf("type=%s;modify=%04d%02d%02d%02d%02d%02d; %s\r\n",
					isCurrentDir ? "cdir" : "dir",
					timeInfo.tm_year + 1900, timeInfo.tm_mon + 1, timeInfo.tm_mday, timeInfo.tm_hour, timeInfo.tm_min, timeInfo.tm_sec,
					name);
	}
	else
	{
		buf->catf("type=file;size=%lu;modify=%04d%02d%02d%02d%02d%02d; %s\r\n",
					size,
					timeInfo.tm_year + 1900, timeInfo.tm_mon + 1, timeInfo.tm_mday, timeInfo.tm_hour, timeInfo.tm_min, timeInfo.tm_sec,
					name);
	}
}

FtpResponder::FtpResponder(NetworkResponder *_ecv_from _ecv_null n) noexcept
	: UploadingNetworkResponder(n), dataSocket(nullptr), passivePort(0), passivePortOpenTime(0), dataBuf(nullptr), restartPosition(0), haveFileToMove(false)
{
}

// Ask the responder to accept this connection, returns true if it did
bool FtpResponder::TryAccept(Socket *_ecv_from s, NetworkProtocol protocol) noexcept
{
	if (responderState == ResponderState::free && protocol == FtpProtocol)
	{
		// Make sure we can get an output buffer before we accept the connection, or we won't be able to reply
		if (outBuf != nullptr || OutputBuffer::Allocate(outBuf))
		{
			clientPointer = 0;
			skt = s;
			dataConnectionTls = false;		// default per RFC 4217: client must send PROT P to use TLS on the data channel
			restartPosition = 0;
			if (reprap.Debug(Module::Webserver))
			{
				debugPrintf("FTP connection accepted\n");
			}

			outBuf->copy("220 RepRapFirmware FTP server\r\n");
			Commit(ResponderState::authenticating);
			haveCompleteLine = false;
			return true;
		}
	}
	else if (responderState == ResponderState::waitingForPasvPort && protocol == FtpDataProtocol && s->GetLocalPort() == passivePort)
	{
		dataSocket = s;
		responderState = ResponderState::pasvPortOpened;

		if (reprap.Debug(Module::Webserver))
		{
			debugPrintf("FTP data connection accepted\n");
		}
		return true;
	}
	return false;
}

// This is called to force termination if we implement the specified protocol
void FtpResponder::TryTerminate(NetworkProtocol protocol, const NetworkInterface *_ecv_from interface) noexcept
{
	if (responderState != ResponderState::free && (protocol == FtpProtocol || protocol == AnyProtocol) && skt != nullptr && skt->GetInterface() == interface)
	{
		// Don't call ConnectionLost here because that releases outbuf, which may be in use by the Network task, and this is called from the Main task
		terminateResponder = true;					// tell the responder to terminate
	}
}

// Do some work, returning true if we did anything significant
bool FtpResponder::Spin() noexcept
{
	if (terminateResponder)
	{
		ConnectionLost();
		terminateResponder = false;
	}

	switch (responderState)
	{
	case ResponderState::free:
		return false;

	case ResponderState::authenticating:
	case ResponderState::reading:
		return ReadData();

	case ResponderState::sending:
		SendData();
		return true;

	case ResponderState::waitingForPasvPort:
		if (!skt->CanSend())
		{
			if (reprap.Debug(Module::Webserver))
			{
				debugPrintf("FTP PASV cancelled: control connection lost, port=%u\n", passivePort);
			}
			ConnectionLost();
			return true;
		}

		if (millis() - passivePortOpenTime > ftpPasvPortTimeout && (outBuf != nullptr || OutputBuffer::Allocate(outBuf)))
		{
			if (reprap.Debug(Module::Webserver))
			{
				debugPrintf("FTP PASV timeout: port=%u elapsed=%lu state=%d\n", passivePort, (unsigned long)(millis() - passivePortOpenTime), (int)responderState);
			}

			outBuf->copy("425 Failed to establish connection.\r\n");
			Commit(ResponderState::reading);

			CloseDataPort();
			return true;
		}
		return false;

	case ResponderState::pasvPortOpened:
		if (dataSocket != nullptr && !dataSocket->CanRead() && !dataSocket->CanSend())
		{
			if (reprap.Debug(Module::Webserver))
			{
				debugPrintf("FTP data connection dropped before transfer command\n");
			}

			CloseDataPort();
			if (outBuf != nullptr || OutputBuffer::Allocate(outBuf))
			{
				outBuf->copy("425 Data connection lost, use PASV again.\r\n");
				Commit(ResponderState::reading);
				return true;
			}
			responderState = ResponderState::reading;
			return true;
		}

		if (dataBuf != nullptr || OutputBuffer::Allocate(dataBuf))
		{
			return ReadData();
		}
		return false;

	case ResponderState::uploading:
		DoUpload();

		if (!uploadError && skt->CanRead())
		{
			ReadData();			// check for incoming ABOR requests
		}
		return true;

	case ResponderState::sendingPasvData:
		SendPassiveData();

		if (!sendError && skt->CanRead())
		{
			ReadData();			// check for incoming ABOR requests
		}
		return true;

	case ResponderState::pasvTransferComplete:
		if (dataSocket != nullptr && dataSocket->IsClosing())
		{
			// Wait for pending data to go first
			return false;
		}

		if (outBuf != nullptr || OutputBuffer::Allocate(outBuf))
		{
			// Is the main FTP connection still available?
			if (skt->CanSend())
			{
				// Yes - send a response
				if (uploadError || sendError)
				{
					outBuf->copy("526 Transfer failed!\r\n");
				}
				else
				{
					outBuf->copy("226 Transfer complete.\r\n");
				}
				Commit(ResponderState::reading);
				CloseDataPort();
			}
			else
			{
				// No - reset our state
				ConnectionLost();
			}

			return true;
		}
		return false;

	default:	// should not happen
		return false;
	}
}

void FtpResponder::Diagnostics(const StringRef& reply) const noexcept
{
	reply.catf( " FTP(%d)", (int)responderState);
}

// This must be called only for the main FTP port
void FtpResponder::ConnectionLost() noexcept
{
	CloseDataPort();
	NetworkResponder::ConnectionLost();
}

// Send our data over the main FTP port.
// We send outBuf first and then outStack. fileBeingSent is reserved for the data port.
void FtpResponder::SendData() noexcept
{
	// Send our output buffer and output stack
	while (!terminateResponder)
	{
		if (outBuf == nullptr)
		{
			outBuf = outStack.Pop();
			if (outBuf == nullptr)
			{
				break;
			}
		}
		const size_t bytesLeft = outBuf->BytesLeft();
		if (bytesLeft == 0)
		{
			outBuf = OutputBuffer::Release(outBuf);
		}
		else
		{
			const size_t sent = skt->Send(reinterpret_cast<const uint8_t *_ecv_array>(outBuf->UnreadData()), bytesLeft);
			if (sent == 0)
			{
				// Check whether the connection has been closed
				if (!skt->CanSend())
				{
					// The connection has been lost or the other end has closed it
					if (reprap.Debug(Module::Webserver))
					{
						debugPrintf("Can't send anymore\n");
					}
					ConnectionLost();
				}
				return;
			}

			outBuf->Taken(sent);				// tell the output buffer how much data we have taken
			if (sent < bytesLeft)
			{
				return;
			}
			outBuf = OutputBuffer::Release(outBuf);
		}
	}

	// If we get here then there is nothing left to send
	skt->Send();						// tell the socket there is no more data

	// If we are going to free up this responder after sending, then we must close the connection
	if (stateAfterSending == ResponderState::free)
	{
		skt->Close();
		skt = nullptr;
	}
	responderState = stateAfterSending;
}

// Send our data over the passive FTP data port.
// We send dataBuf first and then fileBeingSent.
void FtpResponder::SendPassiveData() noexcept
{
	// Send our output buffers
	while (dataBuf != nullptr)
	{
		const size_t bytesLeft = dataBuf->BytesLeft();
		if (bytesLeft == 0)
		{
			dataBuf = OutputBuffer::Release(dataBuf);
		}
		else
		{
			const size_t sent = dataSocket->Send(reinterpret_cast<const uint8_t *_ecv_array>(dataBuf->UnreadData()), bytesLeft);
			if (sent == 0)
			{
				// Check whether the connection has been closed
				if (!dataSocket->CanSend())
				{
					if (reprap.Debug(Module::Webserver))
					{
						debugPrintf("Can't send anymore over the data port\n");
					}

					sendError = true;
					dataSocket = nullptr;
					if (fileBeingSent != nullptr)
					{
						fileBeingSent->Close();
						fileBeingSent = nullptr;
					}

					responderState = ResponderState::pasvTransferComplete;
				}
				return;
			}

			// Tell the output buffer how much data we have taken
			dataBuf->Taken(sent);
			if (sent < bytesLeft)
			{
				return;
			}
			dataBuf = OutputBuffer::Release(dataBuf);
		}
	}

	// If we get here then there are no output buffers left to send
	// If we have a file to send, send it
	if (fileBeingSent != nullptr && fileBuffer == nullptr)
	{
		fileBuffer = NetworkBuffer::Allocate();
		if (fileBuffer == nullptr)
		{
			return;					// no buffer available, try again later
		}
	}

	// If we have a file buffer here, we must be in the process of sending a file
	while (fileBuffer != nullptr)
	{
		if (fileBuffer->IsEmpty() && fileBeingSent != nullptr)
		{
			const int bytesRead = fileBuffer->ReadFromFile(fileBeingSent);
			if (bytesRead != (int)NetworkBuffer::bufferSize)
			{
				// We had a read error or we reached the end of the file
				fileBeingSent->Close();
				fileBeingSent = nullptr;
			}
		}

		if (fileBuffer->IsEmpty())
		{
			// Must have sent the whole file
			fileBuffer->Release();
			fileBuffer = nullptr;
		}
		else
		{
			const size_t remaining = fileBuffer->Remaining();
			const size_t sent = dataSocket->Send(fileBuffer->UnreadData(), remaining);
			if (sent == 0)
			{
				// Check whether the connection has been closed
				if (!dataSocket->CanSend())
				{
					if (reprap.Debug(Module::Webserver))
					{
						debugPrintf("Can't send anymore\n");
					}

					sendError = true;
					dataSocket = nullptr;
					if (fileBeingSent != nullptr)
					{
						fileBeingSent->Close();
						fileBeingSent = nullptr;
					}
					fileBuffer->Release();
					fileBuffer = nullptr;

					responderState = ResponderState::pasvTransferComplete;
				}
				return;
			}

			fileBuffer->Taken(sent);
			if (sent < remaining)
			{
				return;
			}
		}
	}

	// If we get here then there is nothing left to send. Close it as well
	dataSocket->Send();						// tell the socket there is no more data
	dataSocket->Close();
	dataSocket = nullptr;

	responderState = ResponderState::pasvTransferComplete;
}

// Write some more upload data
void FtpResponder::DoUpload() noexcept
{
	// Write incoming data to the file
	const uint8_t *_ecv_array buffer;
	size_t len;
	if (dataSocket->ReadBuffer(buffer, len))
	{
		if (reprap.Debug(Module::Webserver))
		{
			GetPlatform().MessageF(UsbMessage, "Writing %u bytes of upload data\n", len);
		}

		dataSocket->Taken(len);
		if (!fileBeingUploaded.Write(buffer, len))
		{
			uploadError = true;
			GetPlatform().Message(ErrorMessage, "FTP: could not write upload data\n");
			CancelUpload();

			responderState = ResponderState::pasvTransferComplete;
			return;
		}
	}

	// Upload has finished if the connection is closed
	if (!dataSocket->CanRead())
	{
		dataSocket = nullptr;
		responderState = ResponderState::pasvTransferComplete;

		FinishUpload(0, 0, false, 0);
	}
}

// Try to read some data from the main FTP port and return true
// if anything significant could be done
bool FtpResponder::ReadData() noexcept
{
	bool readSomething = false;
	char c;
	while (!haveCompleteLine && skt->ReadChar(c))
	{
		CharFromClient(c);
		readSomething = true;
	}

	if (!readSomething && !skt->CanRead())
	{
		ConnectionLost();
		return true;
	}

	if (haveCompleteLine && (outBuf != nullptr || OutputBuffer::Allocate(outBuf)))
	{
		ProcessLine();
		return true;
	}
	return readSomething;
}

// Keep track of incoming characters
void FtpResponder::CharFromClient(char c) noexcept
{
	switch (c)
	{
	case 0:
		break;

	case '\r':
	case '\n':
		if (clientPointer != 0)
		{
			// This line is complete
			clientMessage[clientPointer] = 0;
			haveCompleteLine = true;
		}
		break;

	default:
		clientMessage[clientPointer++] = c;

		// Make sure we don't overflow the line buffer
		if (clientPointer > ARRAY_UPB(clientMessage))
		{
			clientPointer = 0;
			GetPlatform().Message(UsbMessage, "Webserver: Buffer overflow in FTP server!\n");
		}
		break;
	}
}

// Process the next FTP command
void FtpResponder::ProcessLine() noexcept
{
	if (reprap.Debug(Module::Webserver))
	{
		debugPrintf("FTP request '%s' (state %d)\n", clientMessage, (int)responderState);
	}

	haveCompleteLine = false;
	clientPointer = 0;

	switch (responderState)
	{
	case ResponderState::authenticating:
		haveFileToMove = false;
		filenameBeingProcessed.Clear();
		restartPosition = 0;

		// don't check the user name
		if (StringStartsWith(clientMessage, "USER"))
		{
			outBuf->copy("331 Please specify the password.\r\n");
			Commit(ResponderState::authenticating);
		}
		// but check the password (if set)
		else if (StringStartsWith(clientMessage, "PASS"))
		{
			const char *_ecv_array const password = GetParameter("PASS");
			if (reprap.NoPasswordSet() || reprap.CheckPassword(password))
			{
				currentDirectory.copy("/");

				outBuf->copy("230 Login successful.\r\n");
				Commit(ResponderState::reading);
			}
			else
			{
				outBuf->copy("530 Login incorrect.\r\n");
				Commit();
			}
		}
		// end connection
		else if (StringEqualsIgnoreCase(clientMessage, "QUIT"))
		{
			outBuf->copy("221 Goodbye.\r\n");
			Commit();
		}
		// if it's different, send response 500 to indicate we don't know the code (might be AUTH or so)
		else
		{
			outBuf->copy("500 Unknown login command.\r\n");
			Commit(ResponderState::authenticating);
		}
		break;

	case ResponderState::reading:
		// get system type
		if (StringEqualsIgnoreCase(clientMessage, "SYST"))
		{
			outBuf->copy("215 UNIX Type: L8\r\n");
			Commit(ResponderState::reading);
		}
		// get features
		else if (StringEqualsIgnoreCase(clientMessage, "FEAT"))
		{
			if (skt->UsingTls())
			{
				outBuf->copy(	"211-Features:\r\n"
								"PASV\r\n"
								"PBSZ\r\n"
								"PROT\r\n"
								"SIZE\r\n"
								"MDTM\r\n"
								"MFMT\r\n"
								"REST STREAM\r\n"
								"MLST type*;size*;modify*;\r\n"
								"211 End\r\n"
							);
			}
			else
			{
				outBuf->copy(	"211-Features:\r\n"
								"PASV\r\n"
								"SIZE\r\n"
								"MDTM\r\n"
								"MFMT\r\n"
								"REST STREAM\r\n"
								"MLST type*;size*;modify*;\r\n"
								"211 End\r\n"
							);
			}
			Commit(ResponderState::reading);
		}
		// get current dir
		else if (StringEqualsIgnoreCase(clientMessage, "PWD"))
		{
			outBuf->printf("257 \"%s\"\r\n", currentDirectory.c_str());
			Commit(ResponderState::reading);
		}
		// set current dir
		else if (StringStartsWith(clientMessage, "CWD"))
		{
			const char *_ecv_array const directory = GetParameter("CWD");
			ChangeDirectory(directory);
		}
		// change to parent of current directory
		else if (StringEqualsIgnoreCase(clientMessage, "CDUP"))
		{
			ChangeDirectory("..");
		}
		// switch transfer mode (sends response, but doesn't have any effects)
		else if (StringStartsWith(clientMessage, "TYPE"))
		{
			const char *_ecv_array const type = GetParameter("TYPE");
			if (StringEqualsIgnoreCase(type, "I"))
			{
				outBuf->copy("200 Switching to Binary mode.\r\n");
			}
			else if (StringEqualsIgnoreCase(type, "A"))
			{
				outBuf->copy("200 Switching to ASCII mode.\r\n");
			}
			else
			{
				outBuf->copy("500 Unknown command.\r\n");
			}
			Commit(ResponderState::reading);
		}
		// protection buffer size (required before PROT, only meaningful over TLS)
		else if (StringStartsWith(clientMessage, "PBSZ"))
		{
			outBuf->copy("200 PBSZ=0 OK.\r\n");
			Commit(ResponderState::reading);
		}
		// data channel protection level
		else if (StringStartsWith(clientMessage, "PROT"))
		{
			const char *_ecv_array const level = GetParameter("PROT");
			if (StringEqualsIgnoreCase(level, "P"))
			{
				dataConnectionTls = true;
				outBuf->copy("200 PROT P OK.\r\n");
			}
			else if (StringEqualsIgnoreCase(level, "C"))
			{
				dataConnectionTls = false;
				outBuf->copy("200 PROT C OK.\r\n");
			}
			else
			{
				outBuf->copy("504 Unknown protection level.\r\n");
			}
			Commit(ResponderState::reading);
		}
		// get file size
		else if (StringStartsWith(clientMessage, "SIZE"))
		{
			const char *_ecv_array const filename = GetParameter("SIZE");
			FileStore * const f = GetPlatform().OpenFile(currentDirectory.c_str(), filename, OpenMode::read);
			if (f != nullptr)
			{
				outBuf->printf("213 %lu\r\n", f->Length());
				f->Close();
			}
			else
			{
				outBuf->copy("550 Could not get file size.\r\n");
			}
			Commit(ResponderState::reading);
		}
		// get file modification time
		else if (StringStartsWith(clientMessage, "MDTM"))
		{
			const char *_ecv_array const filename = GetParameter("MDTM");
			String<MaxFilenameLength> location;
			if (MassStorage::CombineName(location.GetRef(), currentDirectory.c_str(), filename) && MassStorage::FileExists(location.c_str()))
			{
				tm timeInfo;
				const time_t modTime = MassStorage::GetLastModifiedTime(location.c_str());
				gmtime_r(&modTime, &timeInfo);
				outBuf->printf("213 %04d%02d%02d%02d%02d%02d\r\n",
								timeInfo.tm_year + 1900, timeInfo.tm_mon + 1, timeInfo.tm_mday, timeInfo.tm_hour, timeInfo.tm_min, timeInfo.tm_sec);
			}
			else
			{
				outBuf->copy("550 File not found.\r\n");
			}
			Commit(ResponderState::reading);
		}
		// set file modification time
		else if (StringStartsWith(clientMessage, "MFMT"))
		{
			const char *_ecv_array const args = GetParameter("MFMT");
			time_t newTime;
			const char *_ecv_array const filename = ParseFtpTimeval(args, newTime);
			String<MaxFilenameLength> location;
			if (filename != nullptr
				&& MassStorage::CombineName(location.GetRef(), currentDirectory.c_str(), filename)
				&& MassStorage::FileExists(location.c_str())
				&& MassStorage::SetLastModifiedTime(location.c_str(), newTime))
			{
				outBuf->printf("213 Modify=%.14s; %s\r\n", args, filename);
			}
			else if (filename == nullptr)
			{
				outBuf->copy("501 Invalid parameters.\r\n");
			}
			else
			{
				outBuf->copy("550 Could not set file modification time.\r\n");
			}
			Commit(ResponderState::reading);
		}
		// list single object properties (machine-readable, RFC 3659)
		else if (StringStartsWith(clientMessage, "MLST"))
		{
			const char *_ecv_array const pathname = GetParameter("MLST");
			const bool isCurrentDir = (pathname[0] == 0);
			const char *_ecv_array const displayName = isCurrentDir ? "." : pathname;
			String<MaxFilenameLength> location;
			FileStore *_ecv_null f = nullptr;
			// For the bare-MLST (current directory) case, use currentDirectory directly: combining it with
			// a "." path segment produces something like "/gcodes/." which FatFs does not resolve as self.
			const bool haveLocation = isCurrentDir
										? (location.copy(currentDirectory.c_str()), true)
										: MassStorage::CombineName(location.GetRef(), currentDirectory.c_str(), pathname);
			if (haveLocation && MassStorage::DirectoryExists(location.c_str()))
			{
				const time_t modTime = MassStorage::GetLastModifiedTime(location.c_str());
				outBuf->printf("250-Listing %s\r\n ", displayName);
				AppendMlsxEntry(outBuf, true, isCurrentDir, 0, modTime, displayName);
				outBuf->cat("250 End\r\n");
			}
			else if ((f = GetPlatform().OpenFile(currentDirectory.c_str(), pathname, OpenMode::read)) != nullptr)
			{
				const uint32_t size = f->Length();
				f->Close();
				const time_t modTime = MassStorage::GetLastModifiedTime(location.c_str());
				outBuf->printf("250-Listing %s\r\n ", displayName);
				AppendMlsxEntry(outBuf, false, false, size, modTime, displayName);
				outBuf->cat("250 End\r\n");
			}
			else
			{
				outBuf->copy("550 Could not get file information.\r\n");
			}
			Commit(ResponderState::reading);
		}
		// set restart position for the next STOR/APPE/RETR
		else if (StringStartsWith(clientMessage, "REST"))
		{
			const char *_ecv_array const posStr = GetParameter("REST");
			const char *_ecv_array endPtr;
			const uint32_t pos = StrToU32(posStr, &endPtr);
			if (endPtr != posStr)
			{
				restartPosition = pos;
				outBuf->printf("350 Restarting at %lu. Send STORE or RETRIEVE to initiate transfer.\r\n", pos);
			}
			else
			{
				outBuf->copy("501 Invalid restart position.\r\n");
			}
			Commit(ResponderState::reading);
		}
		// enter passive mode mode
		else if (StringEqualsIgnoreCase(clientMessage, "PASV"))
		{
			// reset error conditions
			uploadError = sendError = false;

			// try to open random port > 1023
			passivePort = random(1024, 65535);
			passivePortOpenTime = millis();

			if (!skt->GetInterface()->OpenDataPort(passivePort, dataConnectionTls))
			{
				outBuf->copy("425 Failed to open data connection.\r\n");
				Commit(ResponderState::reading);
				break;
			}
			if (reprap.Debug(Module::Webserver))
			{
				debugPrintf("FTP data port open at port %u (%s)\n", passivePort, dataConnectionTls ? "secure" : "insecure");
			}

			// send FTP response
			const IPAddress ipAddress = skt->GetInterface()->GetIPAddress();
			outBuf->printf("227 Entering Passive Mode (%d,%d,%d,%d,%d,%d)\r\n",
					ipAddress.GetQuad(0), ipAddress.GetQuad(1), ipAddress.GetQuad(2), ipAddress.GetQuad(3),
					passivePort / 256, passivePort % 256);
			Commit(ResponderState::waitingForPasvPort);
		}
		// PASV commands are not supported in this state
		else if (StringStartsWith(clientMessage, "LIST") || StringStartsWith(clientMessage, "RETR") || StringStartsWith(clientMessage, "STOR")
				 || StringStartsWith(clientMessage, "MLSD") || StringStartsWith(clientMessage, "APPE"))
		{
			outBuf->copy("425 Use PASV first.\r\n");
			Commit(ResponderState::reading);
		}
		// delete file
		else if (StringStartsWith(clientMessage, "DELE"))
		{
			const char *_ecv_array const filename = GetParameter("DELE");
			if (GetPlatform().Delete(currentDirectory.c_str(), filename))
			{
				outBuf->copy("250 Delete operation successful.\r\n");
			}
			else
			{
				outBuf->copy("550 Delete operation failed.\r\n");
			}
			Commit(ResponderState::reading);
		}
		// delete directory
		else if (StringStartsWith(clientMessage, "RMD"))
		{
			const char *_ecv_array const filename = GetParameter("RMD");
			if (GetPlatform().Delete(currentDirectory.c_str(), filename))
			{
				outBuf->copy("250 Remove directory operation successful.\r\n");
			}
			else
			{
				outBuf->copy("550 Remove directory operation failed.\r\n");
			}
			Commit(ResponderState::reading);
		}
		// make new directory
		else if (StringStartsWith(clientMessage, "MKD"))
		{
			const char *_ecv_array const filename = GetParameter("MKD");
			String<MaxFilenameLength> location;
			if (MassStorage::CombineName(location.GetRef(), currentDirectory.c_str(), filename)
				&& MassStorage::MakeDirectory(location.c_str(), false))
			{
				outBuf->printf("257 \"%s\" created\r\n", location.c_str());
			}
			else
			{
				outBuf->copy("550 Create directory operation failed.\r\n");
			}
			Commit(ResponderState::reading);
		}
		// rename file or directory
		else if (StringStartsWith(clientMessage, "RNFR"))
		{
			const char *_ecv_array const filename = GetParameter("RNFR");
			if (MassStorage::CombineName(filenameBeingProcessed.GetRef(), currentDirectory.c_str(), filename)
				&& MassStorage::FileExists(filenameBeingProcessed.c_str()))
			{
				haveFileToMove = true;
				outBuf->copy("350 Ready to RNTO.\r\n");
			}
			else
			{
				outBuf->copy("550 Invalid file or directory.\r\n");
			}
			Commit(ResponderState::reading);
		}
		else if (StringStartsWith(clientMessage, "RNTO"))
		{
			const char *_ecv_array const filename = GetParameter("RNTO");
			String<MaxFilenameLength> location;
			if (haveFileToMove
				&& MassStorage::CombineName(location.GetRef(), currentDirectory.c_str(), filename)
				&& MassStorage::Rename(filenameBeingProcessed.c_str(), location.c_str(), false, false))
			{
				outBuf->copy("250 Rename successful.\r\n");
			}
			else
			{
				outBuf->copy("500 Could not rename file or directory\r\n");
			}
			haveFileToMove = false;
			Commit(ResponderState::reading);
		}
		// no op
		else if (StringEqualsIgnoreCase(clientMessage, "NOOP"))
		{
			outBuf->copy("200 NOOP okay.\r\n");
			Commit(ResponderState::reading);
		}
		// end connection
		else if (StringEqualsIgnoreCase(clientMessage, "QUIT"))
		{
			haveFileToMove = false;
			filenameBeingProcessed.Clear();
			outBuf->copy("221 Goodbye.\r\n");
			Commit();
		}
		// unknown
		else
		{
			outBuf->copy("500 Unknown command.\r\n");
			Commit(ResponderState::reading);
		}
		break;

	case ResponderState::pasvPortOpened:
		// enter passive mode mode
		if (StringEqualsIgnoreCase(clientMessage, "PASV"))
		{
			outBuf->copy("503 Only one concurrent data connection is supported.\r\n");
			Commit(ResponderState::pasvPortOpened);
		}
		// list directory entries
		else if (StringStartsWith(clientMessage, "LIST"))
		{
			const char *_ecv_array const pathname = GetParameter("LIST");
			String<MaxFilenameLength> location;
			MassStorage::CombineName(location.GetRef(), currentDirectory.c_str(), pathname);
			if (MassStorage::DirectoryExists(location.c_str()))
			{
				// send announcement via ftp main port
				outBuf->copy("150 Here comes the directory listing.\r\n");
				Commit(ResponderState::sendingPasvData);

				// build directory listing, dataBuf is sent later in the Spin loop
				FileInfo fileInfo;
				if (MassStorage::FindFirst(location.c_str(), fileInfo))
				{
					do {
						// Example for a typical UNIX-like file list:
						// "drwxr-xr-x    2 ftp      ftp             0 Apr 11 2013 bin\r\n"
						const char dirChar = (fileInfo.isDirectory) ? 'd' : '-';
						tm timeInfo;
						gmtime_r(&fileInfo.lastModified, &timeInfo);
						dataBuf->catf("%crw-rw-rw- 1 ftp ftp %13lu %s %02d %04d %s\r\n",
								dirChar, fileInfo.size, MassStorage::GetMonthName(timeInfo.tm_mon + 1),
								timeInfo.tm_mday, timeInfo.tm_year + 1900, fileInfo.fileName.c_str());
					} while (MassStorage::FindNext(fileInfo));
				}

				if (dataBuf->Length() == 0)
				{
					// Send an empty line if the directory is empty, else we encounter a quirk with
					// MbedTls because then it fails to shut down the TLS connection correctly
					dataBuf->copy("\r\n");
				}
			}
			else
			{
				outBuf->copy("550 Directory not found.\r\n");
				Commit(ResponderState::pasvPortOpened);
			}
		}
		// list directory entries (machine-readable, RFC 3659)
		else if (StringStartsWith(clientMessage, "MLSD"))
		{
			const char *_ecv_array const pathname = GetParameter("MLSD");
			String<MaxFilenameLength> location;
			MassStorage::CombineName(location.GetRef(), currentDirectory.c_str(), pathname);
			if (MassStorage::DirectoryExists(location.c_str()))
			{
				outBuf->copy("150 Here comes the directory listing.\r\n");
				Commit(ResponderState::sendingPasvData);

				FileInfo fileInfo;
				if (MassStorage::FindFirst(location.c_str(), fileInfo))
				{
					do {
						AppendMlsxEntry(dataBuf, fileInfo.isDirectory, false, fileInfo.size, fileInfo.lastModified, fileInfo.fileName.c_str());
					} while (MassStorage::FindNext(fileInfo));
				}

				if (dataBuf->Length() == 0)
				{
					// Send an empty line if the directory is empty, else we encounter a quirk with
					// MbedTls because then it fails to shut down the TLS connection correctly
					dataBuf->copy("\r\n");
				}
			}
			else
			{
				outBuf->copy("550 Directory not found.\r\n");
				Commit(ResponderState::pasvPortOpened);
			}
		}
		// set restart position for the next STOR/APPE/RETR
		else if (StringStartsWith(clientMessage, "REST"))
		{
			const char *_ecv_array const posStr = GetParameter("REST");
			const char *_ecv_array endPtr;
			const uint32_t pos = StrToU32(posStr, &endPtr);
			if (endPtr != posStr)
			{
				restartPosition = pos;
				outBuf->printf("350 Restarting at %lu. Send STORE or RETRIEVE to initiate transfer.\r\n", pos);
			}
			else
			{
				outBuf->copy("501 Invalid restart position.\r\n");
			}
			Commit(ResponderState::pasvPortOpened);
		}
		// switch transfer mode (sends response, but doesn't have any effects)
		else if (StringStartsWith(clientMessage, "TYPE"))
		{
			const char *_ecv_array const type = GetParameter("TYPE");
			if (StringEqualsIgnoreCase(type, "I"))
			{
				outBuf->copy("200 Switching to Binary mode.\r\n");
			}
			else if (StringEqualsIgnoreCase(type, "A"))
			{
				outBuf->copy("200 Switching to ASCII mode.\r\n");
			}
			else
			{
				outBuf->copy("500 Unknown command.\r\n");
			}
			Commit(ResponderState::pasvPortOpened);
		}
		// upload a file
		else if (StringStartsWith(clientMessage, "STOR"))
		{
			// Variable filenameBeingProcessed is used for both uploading and for renaming files, so clear it here and clear haveFileToMove
			haveFileToMove = false;
			filenameBeingProcessed.Clear();

			const char *_ecv_array const filename = GetParameter("STOR");
			const uint32_t restartAt = restartPosition;
			restartPosition = 0;

			bool ok;
			if (restartAt == 0)
			{
				ok = StartUpload(currentDirectory.c_str(), filename, OpenMode::write);
			}
			else
			{
				// Streamed FTP can only resume by appending, so only honour REST if it matches the file's current size
				FileStore *_ecv_null const existing = GetPlatform().OpenFile(currentDirectory.c_str(), filename, OpenMode::read);
				const uint32_t currentSize = (existing != nullptr) ? existing->Length() : 0;
				if (existing != nullptr)
				{
					existing->Close();
				}
				ok = (existing != nullptr && currentSize == restartAt && StartUpload(currentDirectory.c_str(), filename, OpenMode::append));
			}

			if (ok)
			{
				outBuf->copy("150 OK to send data.\r\n");
				Commit(ResponderState::uploading);
			}
			else
			{
				outBuf->copy("550 Failed to open file.\r\n");
				Commit(ResponderState::reading);
			}
		}
		// upload a file, appending to any existing content
		else if (StringStartsWith(clientMessage, "APPE"))
		{
			haveFileToMove = false;
			filenameBeingProcessed.Clear();
			restartPosition = 0;

			const char *_ecv_array const filename = GetParameter("APPE");
			if (StartUpload(currentDirectory.c_str(), filename, OpenMode::append))
			{
				outBuf->copy("150 OK to send data.\r\n");
				Commit(ResponderState::uploading);
			}
			else
			{
				outBuf->copy("550 Failed to open file.\r\n");
				Commit(ResponderState::reading);
			}
		}
		// download a file
		else if (StringStartsWith(clientMessage, "RETR"))
		{
			const char *_ecv_array const filename = GetParameter("RETR");
			const uint32_t restartAt = restartPosition;
			restartPosition = 0;

			fileBeingSent = GetPlatform().OpenFile(currentDirectory.c_str(), filename, OpenMode::read);
			if (fileBeingSent != nullptr && (restartAt == 0 || fileBeingSent->Seek(restartAt)))
			{
				outBuf->printf("150 Opening data connection for %s (%lu bytes).\r\n", filename, fileBeingSent->Length());
				Commit(ResponderState::sendingPasvData);
			}
			else
			{
				if (fileBeingSent != nullptr)
				{
					fileBeingSent->Close();
					fileBeingSent = nullptr;
				}
				outBuf->copy("550 Failed to open file.\r\n");
				Commit(ResponderState::reading);
			}
		}
		// abort current operation
		else if (StringEqualsIgnoreCase(clientMessage, "ABOR"))
		{
			CloseDataPort();

			outBuf->copy("226 ABOR successful.\r\n");
			Commit(ResponderState::reading);
		}
		// end connection
		else if (StringEqualsIgnoreCase(clientMessage, "QUIT"))
		{
			CloseDataPort();

			outBuf->copy("221 Goodbye.\r\n");
			Commit();
		}
		// unknown command
		else
		{
			outBuf->copy("500 Unknown command.\r\n");
			Commit(ResponderState::pasvPortOpened);
		}
		break;

	case ResponderState::uploading:
	case ResponderState::sendingPasvData:
		// enter passive mode mode
		if (StringEqualsIgnoreCase(clientMessage, "PASV"))
		{
			outBuf->copy("503 Only one concurrent data connection is supported.\r\n");
			Commit(responderState);
		}
		// abort current transfer
		else if (StringEqualsIgnoreCase(clientMessage, "ABOR"))
		{
			CancelUpload();
			CloseDataPort();

			outBuf->copy("226 ABOR successful.\r\n");
			Commit(ResponderState::reading);
		}
		// in theory we could add support for QUIT here but it's not worth the effort
		// unknown command
		else
		{
			outBuf->copy("500 Unknown command.\r\n");
			Commit(responderState);
		}
		break;

	default:
		// do nothing
		break;
	}
}

const char *_ecv_array FtpResponder::GetParameter(const char *_ecv_array after) const noexcept
{
	const size_t commandLength = strlen(after);
	if (commandLength >= ftpMessageLength)
	{
		return "";
	}

	const char *_ecv_array result = clientMessage + strlen(after);
	if (*result != 0)
	{
		++result;
	}
	while (*result == '\t' || *result == ' ')
	{
		++result;
	}
	return result;
}

void FtpResponder::ChangeDirectory(const char *_ecv_array newDirectory) noexcept
{
	String<MaxFilenameLength> combinedPath;
	if (newDirectory[0] != 0)
	{
		// Prepare the new directory path
		if (newDirectory[0] == '/')		// Absolute path
		{
			combinedPath.copy(newDirectory);
		}
		else if (StringEqualsIgnoreCase(newDirectory, "."))
		{
			combinedPath.copy(currentDirectory.c_str());
		}
		else if (StringEqualsIgnoreCase(newDirectory, ".."))	// Go up
		{
			// Check if we're already at the root directory
			if (StringEqualsIgnoreCase(currentDirectory.c_str(), "/"))
			{
				outBuf->copy("550 Failed to change directory.\r\n");
				Commit(responderState);
				return;
			}

			// No - find the parent directory
			combinedPath.copy(currentDirectory.c_str());
			for (int i = combinedPath.strlen() - 2; i >= 0; i--)
			{
				if (combinedPath[i] == '/')
				{
					combinedPath[i + 1] = 0;
					break;
				}
			}
		}
		else									// Go to child directory
		{
			combinedPath.copy(currentDirectory.c_str());
			if (!combinedPath.EndsWith('/') && combinedPath.strlen() > 1)
			{
				combinedPath.cat('/');
			}
			combinedPath.cat(newDirectory);
		}

		// Make sure the new path does not end with a slash, else FatFs won't be able to see the directory
		if (combinedPath.EndsWith('/') && combinedPath.strlen() > 1)
		{
			combinedPath[combinedPath.strlen() - 1] = 0;
		}

		// Verify the final path and change it if possible. The call to DirectoryExists will remove any trailing '/'.
		if (MassStorage::DirectoryExists(combinedPath.GetRef()))
		{
			// If we're at the root then store "/" instead of an empty string, otherwise some FTP clients complain when PWD returns an empty path
			currentDirectory.copy((combinedPath[0] == 0) ? "/" : combinedPath.c_str());
			outBuf->copy("250 Directory successfully changed.\r\n");
			Commit(responderState);
		}
		else
		{
			outBuf->copy("550 Failed to change directory.\r\n");
			Commit(responderState);
		}
	}
	else
	{
		outBuf->copy("550 Failed to change directory.\r\n");
		Commit(responderState);
	}
}

void FtpResponder::CloseDataPort() noexcept
{
	if (reprap.Debug(Module::Webserver))
	{
		debugPrintf("FTP data port is being closed\n");
	}

	passivePort = 0;
	passivePortOpenTime = 0;

	if (dataSocket != nullptr)
	{
		dataSocket->Close();								// close it gracefully
		dataSocket = nullptr;
	}

	if (skt != nullptr)
	{
		// Close the passive listener too (including PASV timeout/failed-connect paths)
		skt->GetInterface()->TerminateDataPort();
	}

	OutputBuffer::ReleaseAll(dataBuf);

	if (fileBeingSent != nullptr)
	{
		fileBeingSent->Close();
		fileBeingSent = nullptr;
	}
}

/*static*/ void FtpResponder::InitStatic() noexcept
{
	// Nothing needed here
}

// This is called when we are shutting down the network or just this protocol. It may be called even if this protocol isn't enabled.
/*static*/ void FtpResponder::Disable() noexcept
{
	// Nothing needed here
}

#endif

// End
