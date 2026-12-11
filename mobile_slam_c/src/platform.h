/*
 * platform.h - the few operating-system services the program needs, behind one small API:
 * a monotonic clock, threads, mutexes + condition variables, UDP sockets and mkdir.
 *
 * Everything else in the program is plain portable C. The Raspberry Pi (Linux) uses the POSIX
 * half of platform.c; a Windows PC uses the Winsock/Win32 half, which lets you test the live
 * (network) mode on the PC with the simulator before moving to the Pi.
 */
#ifndef PLATFORM_H
#define PLATFORM_H

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

#ifdef _WIN32
  #define WIN32_LEAN_AND_MEAN
  #define NOMINMAX
  #include <winsock2.h>
  #include <windows.h>
  typedef CRITICAL_SECTION PlatMutex;
  typedef CONDITION_VARIABLE PlatCond;
  typedef HANDLE PlatThread;
  typedef SOCKET PlatSocket;
  #define PLAT_BAD_SOCKET INVALID_SOCKET
#else
  #include <pthread.h>
  typedef pthread_mutex_t PlatMutex;
  typedef pthread_cond_t PlatCond;
  typedef pthread_t PlatThread;
  typedef int PlatSocket;
  #define PLAT_BAD_SOCKET (-1)
#endif

/* Seconds from an arbitrary starting point that only ever moves forward (immune to the user
 * changing the wall clock). Used to timestamp datagrams the instant they arrive. */
double plat_now_s(void);
void plat_sleep_ms(int ms);

/* Create a directory; succeeds (returns 0) if it already exists. */
int plat_mkdir(const char *path);

/* Create a directory that must NOT already exist: 0 if created, -1 if it exists or failed. */
int plat_mkdir_new(const char *path);
/* Rename `from` to `to`, replacing `to` if it exists (atomic on POSIX). 0 on success. */
int plat_rename_replace(const char *from, const char *to);
/* Free space on the disk holding `path`, in megabytes; negative if unknown. */
double plat_free_mb(const char *path);
/* Push a stdio file's data all the way to the disk (survives a power cut). 0 on success. */
int plat_fsync(FILE *f);
/* Ask the OS to flush every file system to disk. */
void plat_sync_all(void);

/* ---- threads and synchronisation ---------------------------------------------------- */
typedef void (*PlatThreadFn)(void *arg);
int plat_thread_start(PlatThread *t, PlatThreadFn fn, void *arg);   /* 0 on success */
void plat_thread_join(PlatThread *t);

void plat_mutex_init(PlatMutex *m);
void plat_mutex_destroy(PlatMutex *m);
void plat_mutex_lock(PlatMutex *m);
void plat_mutex_unlock(PlatMutex *m);

void plat_cond_init(PlatCond *c);
void plat_cond_destroy(PlatCond *c);
/* Atomically release the (locked) mutex and sleep until signalled or `ms` elapse; the mutex is
 * locked again when this returns. May also wake spuriously, so always re-check your condition. */
void plat_cond_wait_ms(PlatCond *c, PlatMutex *m, int ms);
void plat_cond_signal(PlatCond *c);

/* ---- UDP ---------------------------------------------------------------------------- */
int plat_net_init(void);   /* call once before using sockets (Windows needs WSAStartup) */

/* Open a UDP socket listening on `port` on every interface. `recv_timeout_ms` makes a recv
 * give up (return 0) instead of waiting forever. Returns PLAT_BAD_SOCKET on failure. */
PlatSocket plat_udp_listen(int port, int rcvbuf_bytes, int recv_timeout_ms);
/* Returns bytes received (>0), 0 on timeout, -1 on error / socket closed. */
int plat_udp_recv(PlatSocket s, uint8_t *buf, size_t cap);
/* A client socket for sending (used by the test tools). */
PlatSocket plat_udp_open_sender(void);
int plat_udp_send(PlatSocket s, const char *ip, int port, const uint8_t *buf, size_t len);
void plat_udp_close(PlatSocket s);

#endif
