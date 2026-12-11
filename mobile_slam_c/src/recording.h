/*
 * recording.h - record raw UDP datagrams (with local receive times) so a run can be replayed.
 *
 * Replaying a recording feeds the exact same bytes and arrival times through the pipeline, so
 * you can tune parameters without re-walking the scan.
 *
 * File format (identical to the Python version, so recordings are interchangeable):
 *     10 bytes   "LSLAMREC1\n"
 *     then repeated:  u8 stream id | f64 receive time (s) | u16 payload length | payload bytes
 *     (all little-endian, no padding)
 */
#ifndef RECORDING_H
#define RECORDING_H

#include <stddef.h>
#include <stdint.h>

#define STREAM_LIDAR 0
#define STREAM_IMU 1
#define REC_MAX_PAYLOAD 2048

typedef struct Recorder Recorder;
typedef struct RecReader RecReader;

/* Writer. recorder_open returns NULL if the file cannot be created. */
Recorder *recorder_open(const char *path);
void recorder_write(Recorder *r, int stream, double rx_s, const uint8_t *payload, size_t len);
/* Push everything written so far to the disk (fflush + fsync): call about once a second in a
 * battery-powered logger so a power cut loses at most that second. */
void recorder_sync(Recorder *r);
void recorder_close(Recorder *r);

/* Reader. recreader_open returns NULL if the file is missing or not a recording.
 * recreader_next returns 1 and fills the outputs, or 0 at the end of the file.
 * `payload` must have room for REC_MAX_PAYLOAD bytes. */
RecReader *recreader_open(const char *path);
int recreader_next(RecReader *r, int *stream, double *rx_s, uint8_t *payload, size_t *len);
void recreader_close(RecReader *r);

#endif
