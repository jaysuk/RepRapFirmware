/*
 * SOEM byte order functions. They are in EtherCatPort.cpp.
 */

#ifndef _oshw_
#define _oshw_

#include "soem/soem.h"

#ifdef __cplusplus
extern "C" {
#endif

uint16 oshw_htons(uint16 hostshort);
uint16 oshw_ntohs(uint16 networkshort);
ec_adaptert *oshw_find_adapters(void);
void oshw_free_adapters(ec_adaptert *adapter);

#ifdef __cplusplus
}
#endif

#endif /* _oshw_ */
