#include <stdio.h>

#define BUF_SIZE 4096

int main(int argc, char *argv[])
{
    if (argc != 3) /* ./fcopy <원본> <대상> */
    {
        fprintf(stderr, "usage: %s <src> <dst>\n", argv[0]);
        return 1;
    }

    FILE *src = fopen(argv[1], "rb"); /* b: 바이너리 모드, 내용을 그대로 읽는다 */
    if (src == NULL)
    {
        perror(argv[1]);
        return 1;
    }

    FILE *dst = fopen(argv[2], "wb"); /* 없으면 생성, 있으면 비움 */
    if (dst == NULL)
    {
        perror(argv[2]);
        fclose(src);
        return 1;
    }

    char buf[BUF_SIZE];
    size_t n;
    int err = 0;

    /* fread: 읽은 개수 반환, 파일 끝이나 에러면 0 */
    while ((n = fread(buf, 1, sizeof(buf), src)) > 0)
    {
        if (fwrite(buf, 1, n, dst) != n) /* 읽은 만큼(n)만 쓴다 */
        {
            err = 1;
            break;
        }
    }
    if (ferror(src)) /* 0이 끝 때문인지 에러 때문인지 구분 */
        err = 1;

    if (fclose(dst) != 0) /* 버퍼에 남은 데이터가 이때 실제로 써진다 */
        err = 1;
    fclose(src);

    if (err)
        perror("fcopy");
    return err;
}
