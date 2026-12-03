#include <fcntl.h>  /* open() 함수와 O_RDONLY 같은 플래그 */
#include <stdio.h>  /* fprintf(), perror() 같은 출력 함수 */
#include <unistd.h> /* read(), write(), close() 함수 */

#define BUF_SIZE 4096 /* 한 번에 읽고 쓸 크기 (4KB) */

/* argc: 인자 개수, argv: 인자 문자열 배열
 * 예) ./copy a.txt b.txt  →  argc = 3
 *     argv[0] = "./copy", argv[1] = "a.txt", argv[2] = "b.txt" */
int main(int argc, char *argv[])
{
    if (argc != 3) /* 원본과 대상, 두 개를 정확히 받았는지 확인 */
    {
        fprintf(stderr, "usage: %s <src> <dst>\n", argv[0]); /* 사용법을 에러 출력(stderr)으로 */
        return 1;                                            /* 0이 아니면 실패라는 뜻 */
    }

    int src = open(argv[1], O_RDONLY); /* 원본 파일을 읽기 전용으로 연다 */
    if (src < 0)                       /* 실패하면 -1이 돌아온다 */
    {
        perror(argv[1]); /* "파일이름: 실패 이유" 형식으로 출력 */
        return 1;
    }

    /* 대상 파일을 쓰기 전용으로 연다
     * O_CREAT: 파일이 없으면 새로 만든다
     * O_TRUNC: 파일이 이미 있으면 내용을 비운다
     * 0644: 새로 만들 때 권한 (나는 읽기/쓰기, 다른 사람은 읽기만) */
    int dst = open(argv[2], O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (dst < 0)
    {
        perror(argv[2]);
        close(src); /* 이미 열어 둔 원본은 닫고 끝낸다 */
        return 1;
    }

    char buf[BUF_SIZE]; /* 읽은 데이터를 잠깐 담아 둘 공간 */
    ssize_t n;          /* read()가 실제로 읽은 바이트 수 (에러면 -1) */

    /* read()의 결과:
     *   0보다 큼 → 그만큼 읽었음
     *   0       → 파일 끝에 도달
     *   -1      → 에러
     * 0보다 큰 동안 계속 반복한다 */
    while ((n = read(src, buf, sizeof(buf))) > 0)
    {
        if (write(dst, buf, n) != n) /* 읽은 만큼(n) 그대로 쓴다. 다 못 쓰면 실패 */
        {
            n = -1; /* 아래에서 에러로 처리하도록 표시 */
            break;  /* 반복문 탈출 */
        }
    }
    if (n < 0)          /* 읽기 또는 쓰기 중에 에러가 났다면 */
        perror("copy"); /* 실패 이유 출력 */

    close(src); /* 연 파일은 꼭 닫는다 */
    close(dst);
    return n < 0; /* 에러면 1, 정상이면 0을 돌려준다 */
}
