/* Ask glibc for the POSIX functions (clock_gettime, nanosleep, ...) even under -std=c11. */
#ifndef _WIN32
#define _POSIX_C_SOURCE 200809L
#define _DEFAULT_SOURCE 1 /* also exposes fsync() and sync() under -std=c11 */
#endif

#include "platform.h"

#include <stdlib.h>
#include <string.h>

#ifdef _WIN32
/* =========================== Windows (Win32 + Winsock) =================================== */
#include <direct.h>
#include <io.h>
#include <ws2tcpip.h>

double plat_now_s(void) {
    LARGE_INTEGER f, c;
    QueryPerformanceFrequency(&f);
    QueryPerformanceCounter(&c);
    return (double)c.QuadPart / (double)f.QuadPart;
}
void plat_sleep_ms(int ms) { Sleep((DWORD)ms); }
int plat_mkdir(const char *path) { return (_mkdir(path) == 0 || GetLastError() == ERROR_ALREADY_EXISTS) ? 0 : -1; }

int plat_mkdir_new(const char *path) { return _mkdir(path) == 0 ? 0 : -1; }
int plat_rename_replace(const char *from, const char *to) {
    return MoveFileExA(from, to, MOVEFILE_REPLACE_EXISTING | MOVEFILE_WRITE_THROUGH) ? 0 : -1;
}
double plat_free_mb(const char *path) {
    ULARGE_INTEGER avail;
    if (!GetDiskFreeSpaceExA(path, &avail, NULL, NULL)) return -1.0;
    return (double)avail.QuadPart / (1024.0 * 1024.0);
}
int plat_fsync(FILE *f) { return (fflush(f) == 0 && _commit(_fileno(f)) == 0) ? 0 : -1; }
void plat_sync_all(void) {}

typedef struct { PlatThreadFn fn; void *arg; } ThreadStart;
static DWORD WINAPI thread_trampoline(LPVOID p) {
    ThreadStart ts = *(ThreadStart *)p;
    free(p);
    ts.fn(ts.arg);
    return 0;
}
int plat_thread_start(PlatThread *t, PlatThreadFn fn, void *arg) {
    ThreadStart *ts = (ThreadStart *)malloc(sizeof *ts);
    if (!ts) return -1;
    ts->fn = fn;
    ts->arg = arg;
    *t = CreateThread(NULL, 0, thread_trampoline, ts, 0, NULL);
    if (!*t) { free(ts); return -1; }
    return 0;
}
void plat_thread_join(PlatThread *t) {
    WaitForSingleObject(*t, INFINITE);
    CloseHandle(*t);
}

void plat_mutex_init(PlatMutex *m) { InitializeCriticalSection(m); }
void plat_mutex_destroy(PlatMutex *m) { DeleteCriticalSection(m); }
void plat_mutex_lock(PlatMutex *m) { EnterCriticalSection(m); }
void plat_mutex_unlock(PlatMutex *m) { LeaveCriticalSection(m); }
void plat_cond_init(PlatCond *c) { InitializeConditionVariable(c); }
void plat_cond_destroy(PlatCond *c) { (void)c; }
void plat_cond_wait_ms(PlatCond *c, PlatMutex *m, int ms) { SleepConditionVariableCS(c, m, (DWORD)ms); }
void plat_cond_signal(PlatCond *c) { WakeConditionVariable(c); }

int plat_net_init(void) {
    WSADATA d;
    return WSAStartup(MAKEWORD(2, 2), &d) == 0 ? 0 : -1;
}
PlatSocket plat_udp_listen(int port, int rcvbuf, int timeout_ms) {
    SOCKET s = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (s == INVALID_SOCKET) return PLAT_BAD_SOCKET;
    setsockopt(s, SOL_SOCKET, SO_RCVBUF, (const char *)&rcvbuf, sizeof rcvbuf);
    DWORD to = (DWORD)timeout_ms; /* Windows takes the timeout as a plain number of milliseconds */
    setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, (const char *)&to, sizeof to);
    struct sockaddr_in a;
    memset(&a, 0, sizeof a);
    a.sin_family = AF_INET;
    a.sin_addr.s_addr = htonl(INADDR_ANY);
    a.sin_port = htons((u_short)port);
    if (bind(s, (struct sockaddr *)&a, sizeof a) != 0) { closesocket(s); return PLAT_BAD_SOCKET; }
    return s;
}
int plat_udp_recv(PlatSocket s, uint8_t *buf, size_t cap) {
    int n = recv(s, (char *)buf, (int)cap, 0);
    if (n >= 0) return n;
    int e = WSAGetLastError();
    return (e == WSAETIMEDOUT || e == WSAEWOULDBLOCK || e == WSAECONNRESET) ? 0 : -1;
}
PlatSocket plat_udp_open_sender(void) {
    SOCKET s = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    return s == INVALID_SOCKET ? PLAT_BAD_SOCKET : s;
}
int plat_udp_send(PlatSocket s, const char *ip, int port, const uint8_t *buf, size_t len) {
    struct sockaddr_in a;
    memset(&a, 0, sizeof a);
    a.sin_family = AF_INET;
    a.sin_port = htons((u_short)port);
    inet_pton(AF_INET, ip, &a.sin_addr);
    return sendto(s, (const char *)buf, (int)len, 0, (struct sockaddr *)&a, sizeof a) < 0 ? -1 : 0;
}
void plat_udp_close(PlatSocket s) { closesocket(s); }

#else
/* =========================== POSIX (Linux / Raspberry Pi OS) ============================= */
#include <arpa/inet.h>
#include <errno.h>
#include <netinet/in.h>
#include <stdio.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/statvfs.h>
#include <sys/time.h>
#include <time.h>
#include <unistd.h>
#include <string.h>

double plat_now_s(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + (double)ts.tv_nsec * 1e-9;
}
void plat_sleep_ms(int ms) {
    struct timespec ts = {ms / 1000, (long)(ms % 1000) * 1000000L};
    nanosleep(&ts, NULL);
}
int plat_mkdir(const char *path) { return (mkdir(path, 0777) == 0 || errno == EEXIST) ? 0 : -1; }
int plat_mkdir_new(const char *path) { return mkdir(path, 0777) == 0 ? 0 : -1; }
int plat_rename_replace(const char *from, const char *to) { return rename(from, to) == 0 ? 0 : -1; }
double plat_free_mb(const char *path) {
    struct statvfs s;
    if (statvfs(path, &s) != 0) return -1.0;
    return (double)s.f_bavail * (double)s.f_frsize / (1024.0 * 1024.0);
}
int plat_fsync(FILE *f) { return (fflush(f) == 0 && fsync(fileno(f)) == 0) ? 0 : -1; }
void plat_sync_all(void) { sync(); }

typedef struct { PlatThreadFn fn; void *arg; } ThreadStart;
static void *thread_trampoline(void *p) { /* pthreads wants `void *f(void *)`; our API is `void f(void *)` */
    ThreadStart ts = *(ThreadStart *)p;
    free(p);
    ts.fn(ts.arg);
    return NULL;
}
int plat_thread_start(PlatThread *t, PlatThreadFn fn, void *arg) {
    ThreadStart *ts = (ThreadStart *)malloc(sizeof *ts);
    if (!ts) return -1;
    ts->fn = fn;
    ts->arg = arg;
    if (pthread_create(t, NULL, thread_trampoline, ts) != 0) { free(ts); return -1; }
    return 0;
}
void plat_thread_join(PlatThread *t) { pthread_join(*t, NULL); }

void plat_mutex_init(PlatMutex *m) { pthread_mutex_init(m, NULL); }
void plat_mutex_destroy(PlatMutex *m) { pthread_mutex_destroy(m); }
void plat_mutex_lock(PlatMutex *m) { pthread_mutex_lock(m); }
void plat_mutex_unlock(PlatMutex *m) { pthread_mutex_unlock(m); }

void plat_cond_init(PlatCond *c) {
    pthread_condattr_t attr;                       /* make timeouts use the monotonic clock */
    pthread_condattr_init(&attr);
    pthread_condattr_setclock(&attr, CLOCK_MONOTONIC);
    pthread_cond_init(c, &attr);
    pthread_condattr_destroy(&attr);
}
void plat_cond_destroy(PlatCond *c) { pthread_cond_destroy(c); }
void plat_cond_wait_ms(PlatCond *c, PlatMutex *m, int ms) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);           /* pthread timeouts are ABSOLUTE times */
    ts.tv_sec += ms / 1000;
    ts.tv_nsec += (long)(ms % 1000) * 1000000L;
    if (ts.tv_nsec >= 1000000000L) { ts.tv_sec++; ts.tv_nsec -= 1000000000L; }
    pthread_cond_timedwait(c, m, &ts);
}
void plat_cond_signal(PlatCond *c) { pthread_cond_signal(c); }

int plat_net_init(void) { return 0; } /* nothing to do on POSIX */
PlatSocket plat_udp_listen(int port, int rcvbuf, int timeout_ms) {
    int s = socket(AF_INET, SOCK_DGRAM, 0);
    if (s < 0) return PLAT_BAD_SOCKET;
    setsockopt(s, SOL_SOCKET, SO_RCVBUF, &rcvbuf, sizeof rcvbuf);
    struct timeval tv = {timeout_ms / 1000, (timeout_ms % 1000) * 1000};
    setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);
    struct sockaddr_in a;
    memset(&a, 0, sizeof a);
    a.sin_family = AF_INET;
    a.sin_addr.s_addr = htonl(INADDR_ANY);
    a.sin_port = htons((uint16_t)port);
    if (bind(s, (struct sockaddr *)&a, sizeof a) != 0) { close(s); return PLAT_BAD_SOCKET; }
    return s;
}
int plat_udp_recv(PlatSocket s, uint8_t *buf, size_t cap) {
    ssize_t n = recv(s, buf, cap, 0);
    if (n >= 0) return (int)n;
    return (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) ? 0 : -1;
}
PlatSocket plat_udp_open_sender(void) {
    int s = socket(AF_INET, SOCK_DGRAM, 0);
    return s < 0 ? PLAT_BAD_SOCKET : s;
}
int plat_udp_send(PlatSocket s, const char *ip, int port, const uint8_t *buf, size_t len) {
    struct sockaddr_in a;
    memset(&a, 0, sizeof a);
    a.sin_family = AF_INET;
    a.sin_port = htons((uint16_t)port);
    inet_pton(AF_INET, ip, &a.sin_addr);
    return sendto(s, buf, len, 0, (struct sockaddr *)&a, sizeof a) < 0 ? -1 : 0;
}
void plat_udp_close(PlatSocket s) { close(s); }
#endif
