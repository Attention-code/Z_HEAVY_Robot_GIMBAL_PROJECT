/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file         sysmem.c
  * @brief        This file provides code for the system memory management.
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "sysmem.h"

#include <errno.h>
#include <stdint.h>

/**
 * @brief Extend the heap used by malloc.
 * @param  incr: Number of bytes to add to the heap.
 * @retval Prior pointer to the heap.
 */
uint8_t *_sbrk(ptrdiff_t incr)
{
  extern uint8_t _end;            /* Symbol defined in the linker script */
  extern uint8_t _estack;         /* Symbol defined in the linker script */
  extern uint32_t _Min_Heap_Size; /* Symbol defined in the linker script */
  extern uint32_t _Min_Stack_Size; /* Symbol defined in the linker script */

  const uint32_t stack_limit = (uint32_t)&_estack - (uint32_t)&_Min_Stack_Size;
  const uint8_t *max_heap = (uint8_t *)(stack_limit - (uint32_t)&_Min_Heap_Size);

  static uint8_t *heap_end = NULL;
  uint8_t *prev_heap_end;

  /* Initialize heap end at first call */
  if (heap_end == NULL)
  {
    heap_end = &_end;
  }

  prev_heap_end = heap_end;

  if ((uint32_t)heap_end + incr > max_heap)
  {
    /* Heap and stack collision */
    errno = ENOMEM;
    return (uint8_t *)-1;
  }

  heap_end += incr;

  return (uint8_t *)prev_heap_end;
}
