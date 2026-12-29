// Host test of FsImage: parse an .fs file in odd-sized pieces, write the flash image.
//   main <file.fs> <out.bin>
#include "fs_image.h"
#include <stdio.h>
#include <stdlib.h>

int main(int argc, char **argv)
{
    if (argc < 3) { fprintf(stderr, "usage: %s file.fs out.bin\n", argv[0]); return 2; }
    FILE *f = fopen(argv[1], "rb");
    if (!f) { perror(argv[1]); return 2; }
    static uint8_t img[2 << 20];
    FsImage fs(img, sizeof(img));
    char buf[1237];
    size_t n;
    while ((n = fread(buf, 1, sizeof(buf), f)) > 0)
        if (!fs.feed(buf, n)) break;
    fclose(f);
    if (!fs.finish()) { printf("error: %s\n", fs.error()); return 1; }
    printf("%zu bytes, idcode %08x\n", fs.size(), fs.idcode());
    FILE *o = fopen(argv[2], "wb");
    fwrite(img, 1, fs.size(), o);
    fclose(o);
    return 0;
}
