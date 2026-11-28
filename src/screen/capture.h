// PipeWire screen-cast consumer: receives frames of the stream the portal handed out and
// keeps the newest one in memory for the renderer to upload.
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct rn_capture rn_capture;

typedef enum { RN_PIXELS_BGRA = 0, RN_PIXELS_RGBA = 1 } rn_pixel_order;

// Takes ownership of pipewire_fd (from the portal's OpenPipeWireRemote).
rn_capture* rn_capture_start(int pipewire_fd, uint32_t node_id);
void rn_capture_stop(rn_capture* c);

// If a frame newer than *serial exists, locks it, updates *serial and returns tightly
// packed 4-byte pixels (stride = width * 4). Call rn_capture_unlock() after uploading.
// Returns NULL (and holds no lock) when there is nothing new.
const uint8_t* rn_capture_lock_frame(rn_capture* c, uint64_t* serial, int* width, int* height,
                                     rn_pixel_order* order);
void rn_capture_unlock(rn_capture* c);

// True once the stream has failed or ended; *why gets a short reason.
bool rn_capture_failed(rn_capture* c, const char** why);

#ifdef __cplusplus
}
#endif
