// SES V300 (Gecko Slide): slide & OTA upload protocol (SLD2 dynamic sector pool + GSZ1 compressed slides).
//
// Everything is in pages of 256 bytes, sent as 16 chunks of 16 bytes. All multi-byte values are little endian.
// Phone -> tag (RX characteristic):
//   10 mode total(4) [slot [codec]]  BEGIN:
//      mode 1 = external flash slide slot 1..31 (codec 0=raw 27,840 B [default if len==7], 1=GSZ1 compressed)
//      mode 2 = internal flash OTA Slot B
//   11 idx(2) data(16)               CHUNK
//   12 page(2)                       PAGE commit
//   13                               END (commits SLD2 header page 0 LAST; cleans old sectors if atomic replace)
//   14                               ABORT
//   24 slot                          SLOT VERIFY (checks SLD2 header + stored payload CRC32)
//   25 A5                            ERASE ALL SLIDES (erases all data sectors 0..fl_data_sectors()-1)
//   26 slot                          DELETE SINGLE SLOT (erases slot's sectors, notifies 0xA6 slot status freed)
// Tag -> phone (TX notifications):
//   90 status mode [slot]            BEGIN answer (0=ok, 1=bad params/busy, 3=no flash space, 4=erase failed)
//   92 page(2) status [exp(2)]       page committed (0), out of order (1), storage/format error (2)
//   93 page(2) mask(2)               page incomplete
//   94 status crc(4) total(4)        END answer (0=ok, 1=incomplete, 2=error)
//   A4 slot status total(4) crc(4)   SLOT VERIFY answer (0=ok, 1=no record, 2=CRC mismatch, 9=busy/bad)
//   A5 status count                  ERASE ALL answer
//   A6 slot status freed_sectors     DELETE SINGLE SLOT answer (0=ok, 1=empty/bad, 2=busy, 4=erase error)
#ifndef BLE_UP_H
#define BLE_UP_H

#include <stdint.h>
#include <stdbool.h>

void up_reset(void);
bool up_write(const uint8_t *v, uint8_t len);
void up_poll(void);

// True when no upload, verify, delete or erase-all is running.
bool up_idle(void);

// Shared 2 KiB scratch buffer (aliases upload ring buffer; ONLY valid while up_idle() is true!).
uint8_t *up_scratch_buf(void);

// CRC-32 (IEEE, matches zlib / Web UI)
uint32_t up_crc32(uint32_t crc, const uint8_t *p, uint32_t n);

#endif
