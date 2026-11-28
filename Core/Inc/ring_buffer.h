/**
  ******************************************************************************
  * @file           : ring_buffer.h
  * @brief          : Header for lock-free byte ring buffer (FIFO)
  ******************************************************************************
  */

#ifndef __RING_BUFFER_H
#define __RING_BUFFER_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

#define RING_BUFFER_SIZE 256U

typedef struct {
    uint8_t buffer[RING_BUFFER_SIZE];
    volatile uint16_t head;
    volatile uint16_t tail;
} ring_buffer_t;

void ring_buffer_init(ring_buffer_t *rb);
bool ring_buffer_put(ring_buffer_t *rb, uint8_t byte);
bool ring_buffer_get(ring_buffer_t *rb, uint8_t *byte);
bool ring_buffer_peek(const ring_buffer_t *rb, uint8_t *byte);
uint16_t ring_buffer_available(const ring_buffer_t *rb);
bool ring_buffer_is_empty(const ring_buffer_t *rb);
bool ring_buffer_is_full(const ring_buffer_t *rb);
void ring_buffer_flush(ring_buffer_t *rb);

#ifdef __cplusplus
}
#endif

#endif /* __RING_BUFFER_H */
