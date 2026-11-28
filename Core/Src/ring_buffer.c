/**
  ******************************************************************************
  * @file           : ring_buffer.c
  * @brief          : Implementation of lock-free byte ring buffer (FIFO)
  ******************************************************************************
  */

#include "ring_buffer.h"

void ring_buffer_init(ring_buffer_t *rb)
{
    if (rb == 0) {
        return;
    }
    rb->head = 0;
    rb->tail = 0;
}

bool ring_buffer_put(ring_buffer_t *rb, uint8_t byte)
{
    if (rb == 0) {
        return false;
    }
    uint16_t next_head = (uint16_t)((rb->head + 1U) % RING_BUFFER_SIZE);
    if (next_head == rb->tail) {
        /* Buffer is full: discard byte or drop oldest (here we report full/discard) */
        return false;
    }
    rb->buffer[rb->head] = byte;
    rb->head = next_head;
    return true;
}

bool ring_buffer_get(ring_buffer_t *rb, uint8_t *byte)
{
    if ((rb == 0) || (byte == 0)) {
        return false;
    }
    if (rb->head == rb->tail) {
        /* Buffer is empty */
        return false;
    }
    *byte = rb->buffer[rb->tail];
    rb->tail = (uint16_t)((rb->tail + 1U) % RING_BUFFER_SIZE);
    return true;
}

bool ring_buffer_peek(const ring_buffer_t *rb, uint8_t *byte)
{
    if ((rb == 0) || (byte == 0)) {
        return false;
    }
    if (rb->head == rb->tail) {
        return false;
    }
    *byte = rb->buffer[rb->tail];
    return true;
}

uint16_t ring_buffer_available(const ring_buffer_t *rb)
{
    if (rb == 0) {
        return 0;
    }
    if (rb->head >= rb->tail) {
        return (uint16_t)(rb->head - rb->tail);
    }
    return (uint16_t)(RING_BUFFER_SIZE - (rb->tail - rb->head));
}

bool ring_buffer_is_empty(const ring_buffer_t *rb)
{
    if (rb == 0) {
        return true;
    }
    return (rb->head == rb->tail);
}

bool ring_buffer_is_full(const ring_buffer_t *rb)
{
    if (rb == 0) {
        return false;
    }
    return (((rb->head + 1U) % RING_BUFFER_SIZE) == rb->tail);
}

void ring_buffer_flush(ring_buffer_t *rb)
{
    if (rb == 0) {
        return;
    }
    rb->tail = rb->head;
}
