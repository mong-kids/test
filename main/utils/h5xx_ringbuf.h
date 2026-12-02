/**
 * @file h5xx_ringbuf.h
 * @brief Lock-free single-producer single-consumer ring buffer (byte queue)
 *
 * Thread-safe when one core/task writes AND a different one reads.
 * Uses memcpy for variable-size "packet" enqueue/dequeue.
 * IRAM-safe; no FreeRTOS calls inside enqueue/dequeue.
 */

#ifndef H5XX_RINGBUF_H
#define H5XX_RINGBUF_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint8_t *buf;
    size_t   size;
    volatile size_t head;  /* write index (producer) */
    volatile size_t tail;  /* read index  (consumer) */
} h5xx_ringbuf_t;

/**
 * @brief Initialize a ring buffer with a pre-allocated buffer.
 *
 * @param rb        Ring buffer handle (output)
 * @param buf       Pre-allocated storage (NOT copied)
 * @param buf_size  Size of buf in bytes. Should be a power of 2 for
 *                  efficient modulo but this is not required.
 */
void h5xx_ringbuf_init(h5xx_ringbuf_t *rb, uint8_t *buf, size_t buf_size);

/** Reset the ring buffer to empty state. NOT thread-safe. */
void h5xx_ringbuf_reset(h5xx_ringbuf_t *rb);

/** @return true if ring buffer contains 0 bytes */
bool h5xx_ringbuf_empty(const h5xx_ringbuf_t *rb);

/** @return Current filled bytes count */
size_t h5xx_ringbuf_count(const h5xx_ringbuf_t *rb);

/** @return Current free bytes count (< size-1 because one slot is always free) */
size_t h5xx_ringbuf_free(const h5xx_ringbuf_t *rb);

/**
 * @brief Write a blob of bytes into the ring buffer.
 *
 * @return true on success, false if not enough space.
 */
bool h5xx_ringbuf_write(h5xx_ringbuf_t *rb, const void *data, size_t len);

/**
 * @brief Read up to `len` bytes from the ring buffer.
 *
 * @param rb        Handle
 * @param out       Destination buffer (may be NULL for peek/flush)
 * @param len       Max bytes to read
 * @return          Bytes actually read
 */
size_t h5xx_ringbuf_read(h5xx_ringbuf_t *rb, void *out, size_t len);

/**
 * @brief Peek `len` bytes without advancing the read pointer.
 *
 * @return Bytes actually peeked (0 if not enough data available)
 */
size_t h5xx_ringbuf_peek(const h5xx_ringbuf_t *rb, void *out, size_t len);

#ifdef __cplusplus
}
#endif

#endif /* H5XX_RINGBUF_H */
