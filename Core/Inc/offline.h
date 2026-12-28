#ifndef OFFLINE_H
#define OFFLINE_H
#include <stdint.h>
void Offline_Init(void);
void Offline_Service(void);
void Offline_KeyEdge(void);
uint8_t Offline_KeyStop(void);
uint8_t Offline_Status(void);
uint8_t Offline_AllowStart(void);
#endif
