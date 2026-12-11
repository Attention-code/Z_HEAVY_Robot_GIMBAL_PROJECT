/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file         sysmem.h
  * @brief        System memory management header.
  ******************************************************************************
  */
/* USER CODE END Header */
#ifndef __SYSMEM_H
#define __SYSMEM_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stddef.h>
#include <stdint.h>

uint8_t *_sbrk(ptrdiff_t incr);

#ifdef __cplusplus
}
#endif

#endif /* __SYSMEM_H */
