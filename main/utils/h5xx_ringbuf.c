/**
 * @file h5xx_ringbuf.c
 * @brief Lock-free SPSC ring buffer implementation
 */

#include "h5xx_ringbuf.h"
#include <string.h>
#include "esp_attr.h"

static inline size_t min_size(size_t a, size_t b)
{
    return (a < b) ? a : b;
}

void h5xx_ringbuf_init(h5xx_ringbuf_t *rb, uint8_t *buf, size_t buf_size)
{
    rb->buf  = buf;
    rb->size = buf_size;
    rb->head = 0;
    rb->tail = 0;
}

void h5xx_ringbuf_reset(h5xx_ringbuf_t *rb)
{
    rb->head = 0;
    rb->tail = 0;
}

bool h5xx_ringbuf_empty(const h5xx_ringbuf_t *rb)
{
    return (rb->head == rb->tail);
}

size_t h5xx_ringbuf_count(const h5xx_ringbuf_t *rb)
{
    size_t h = rb->head;
    size_t t = rb->tail;
    if (h >= t) {
        return h - t;
    }
    return (rb->size - t) + h;
}

size_t h5xx_ringbuf_free(const h5xx_ringbuf_t *rb)
{
    /* Always keep 1 byte empty so (head == tail) always means "empty" */
    return rb->size - 1 - h5xx_ringbuf_count(rb);
}

bool h5xx_ringbuf_write(h5xx_ringbuf_t *rb, const void *data, size_t len)
{
    if (len == 0 || !data) {
        return true;
    }
    if (h5xx_ringbuf_free(rb) < len) {
        return false;
    }
    const uint8_t *src = (const uint8_t *)data;
    size_t h = rb->head;
    size_t first_chunk = rb->size - h;
    if (len <= first_chunk) {
        memcpy(&rb->buf[h], src, len);
    } else {
        memcpy(&rb->buf[h], src, first_chunk);
        memcpy(rb->buf, src + first_chunk, len - first_chunk);
    }
    rb->head = (h + len) % rb->size;
    return true;
}

size_t h5xx_ringbuf_read(h5xx_ringbuf_t *rb, void *out, size_t len)
{
    size_t available = h5xx_ringbuf_count(rb);
    if (available == 0 || len == 0) {
        return 0;
    }
    size_t to_read = min_size(available, len);
    size_t t = rb->tail;
    size_t first_chunk = rb->size - t;
    if (to_read <= first_chunk) {
        if (out) memcpy(out, &rb->buf[t], to_read);
    } else {
        if (out) {
            memcpy(out, &rb->buf[t], first_chunk);
            memcpy((uint8_t *)out + first_chunk, rb->buf, to_read - first_chunk);
        }
    }
    rb->tail = (t + to_read) % rb->size;
    return to_read;
}

size_t h5xx_ringbuf_peek(const h5xx_ringbuf_t *rb, void *out, size_t len)
{
    size_t available = h5xx_ringbuf_count(rb);
    if (available == 0 || len == 0 || !out) {
        return 0;
    }
    size_t to_read = min_size(available, len);
    size_t t = rb->tail;
    size_t first_chunk = rb->size - t;
    if (to_read <= first_chunk) {
        memcpy(out, &rb->buf[t], to_read);
    } else {
        memcpy(out, &rb->buf[t], first_chunk);
        memcpy((uint8_t *)out + first_chunk, rb->buf, to_read - first_chunk);
    }
    return to_read;
}
