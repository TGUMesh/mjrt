/* Stub of QNX <dirent.h>: QNX's struct dirent has d_offset and d_namelen. */
#ifndef STUB_DIRENT_H
#define STUB_DIRENT_H
#include <stdint.h>
#include <sys/types.h>
struct dirent { ino_t d_ino; off_t d_offset; int16_t d_reclen; int16_t d_namelen; char d_name[1]; };
typedef struct stub_dir DIR;
DIR *opendir(const char *name);
struct dirent *readdir(DIR *dirp);
int closedir(DIR *dirp);
#endif
