/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file         syscalls.c
  * @brief        System Service Calls for newlib (stub implementations).
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "syscalls.h"

#include <errno.h>
#include <stdint.h>
#include <sys/times.h>
#include <sys/time.h>

#undef errno
extern int errno;

/* USER CODE BEGIN Includes */
/* USER CODE END Includes */

/* External symbols defined in the linker script */
extern uint8_t _end;
extern uint8_t _estack;
extern uint32_t _Min_Heap_Size;
extern uint32_t _Min_Stack_Size;

uint8_t *__env[1] = { 0 };
char **environ = (char **)__env;

/* USER CODE BEGIN 0 */
/* USER CODE END 0 */

int _close(int fd)
{
  /* USER CODE BEGIN _close */
  (void)fd;
  return -1;
  /* USER CODE END _close */
}

int _execve(char *name, char **argv, char **env)
{
  /* USER CODE BEGIN _execve */
  (void)name;
  (void)argv;
  (void)env;
  errno = ENOMEM;
  return -1;
  /* USER CODE END _execve */
}

void _exit(int status)
{
  /* USER CODE BEGIN _exit */
  (void)status;
  while (1)
  {
  }
  /* USER CODE END _exit */
}

int _fork(void)
{
  /* USER CODE BEGIN _fork */
  errno = ENOMEM;
  return -1;
  /* USER CODE END _fork */
}

int _fstat(int fd, struct stat *st)
{
  /* USER CODE BEGIN _fstat */
  (void)fd;
  st->st_mode = S_IFCHR;
  return 0;
  /* USER CODE END _fstat */
}

int _getpid(void)
{
  /* USER CODE BEGIN _getpid */
  return 1;
  /* USER CODE END _getpid */
}

int _isatty(int fd)
{
  /* USER CODE BEGIN _isatty */
  (void)fd;
  return 1;
  /* USER CODE END _isatty */
}

int _kill(int pid, int sig)
{
  /* USER CODE BEGIN _kill */
  (void)pid;
  (void)sig;
  errno = EINVAL;
  return -1;
  /* USER CODE END _kill */
}

int _link(char *old, char *new)
{
  /* USER CODE BEGIN _link */
  (void)old;
  (void)new;
  errno = EMLINK;
  return -1;
  /* USER CODE END _link */
}

off_t _lseek(int fd, off_t ptr, int dir)
{
  /* USER CODE BEGIN _lseek */
  (void)fd;
  (void)ptr;
  (void)dir;
  return 0;
  /* USER CODE END _lseek */
}

int _open(char *path, int flags, ...)
{
  /* USER CODE BEGIN _open */
  (void)path;
  (void)flags;
  /* Pretend we're always successful */
  return 1;
  /* USER CODE END _open */
}

int _read(int fd, char *buf, int size)
{
  /* USER CODE BEGIN _read */
  (void)fd;
  (void)buf;
  (void)size;
  return 0;
  /* USER CODE END _read */
}

int _stat(char *file, struct stat *st)
{
  /* USER CODE BEGIN _stat */
  (void)file;
  st->st_mode = S_IFCHR;
  return 0;
  /* USER CODE END _stat */
}

clock_t _times(struct tms *buf)
{
  /* USER CODE BEGIN _times */
  (void)buf;
  return 0;
  /* USER CODE END _times */
}

int _unlink(char *name)
{
  /* USER CODE BEGIN _unlink */
  (void)name;
  errno = ENOENT;
  return -1;
  /* USER CODE END _unlink */
}

int _wait(int *status)
{
  /* USER CODE BEGIN _wait */
  (void)status;
  errno = ECHILD;
  return -1;
  /* USER CODE END _wait */
}

int _write(int fd, char *buf, int size)
{
  /* USER CODE BEGIN _write */
  (void)fd;
  (void)buf;
  (void)size;
  return 0;
  /* USER CODE END _write */
}
