#include <fcntl.h>
#include <stdio.h>
#include <unistd.h>

#define BUF_SIZE 4096

int main(int argc, char *argv[])
{
    printf("argc : %d\n", argc);
    // for (int i = 0; i < argc - 1; i++)
    // {
    //     printf("ar")
    // }
    if (argc != 3) /* ./copy <원본> <대상> */
    {
        fprintf(stderr, "usage: %s <src> <dst>\n", argv[0]);
        return 1;
    }

    int src = open(argv[1], O_RDONLY);
    if (src < 0)
    {
        perror(argv[1]);
        return 1;
    }

    /* 없으면 생성(O_CREAT), 있으면 비움(O_TRUNC), 권한 0644 */
    int dst = open(argv[2], O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (dst < 0)
    {
        perror(argv[2]);
        close(src);
        return 1;
    }

    char buf[BUF_SIZE];
    ssize_t n;

    /* read: 읽은 바이트 수 반환, 파일 끝이면 0, 에러면 -1 */
    while ((n = read(src, buf, sizeof(buf))) > 0)
    {
        if (write(dst, buf, n) != n) /* 읽은 만큼(n)만 쓴다 */
        {
            n = -1;
            break;
        }
    }
    if (n < 0)
        perror("copy");

    close(src);
    close(dst);
    return n < 0; /* 에러면 1, 정상이면 0 */
}
