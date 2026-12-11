/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file         syscalls.h
  * @brief        System Service Calls header.
  ******************************************************************************
  */
/* USER CODE END Header */
#ifndef __SYSCALLS_H
#define __SYSCALLS_H

#ifdef __cplusplus
extern "C" {
#endif

#include <sys/stat.h>
#include <sys/times.h>
#include <sys/time.h>
#include <stdint.h>

int _close(int fd);
int _execve(char *name, char **argv, char **env);
void _exit(int status);
int _fork(void);
int _fstat(int fd, struct stat *st);
int _getpid(void);
int _isatty(int fd);
int _kill(int pid, int sig);
int _link(char *old, char *new);
off_t _lseek(int fd, off_t ptr, int dir);
int _open(char *path, int flags, ...);
int _read(int fd, char *buf, int size);
int _stat(char *file, struct stat *st);
clock_t _times(struct tms *buf);
int _unlink(char *name);
int _wait(int *status);
int _write(int fd, char *buf, int size);

#ifdef __cplusplus
}
#endif

#endif /* __SYSCALLS_H */
