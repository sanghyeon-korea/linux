#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <signal.h>
#include <errno.h>
#include <string.h>
#include <sys/types.h>

/* 시그널 핸들러 함수 포인터 타입: int(시그널 번호)를 받고 void 반환 */
typedef void (*sighandler_t)(int);
pid_t pid; /* 핸들러에서도 쓰려고 전역으로 둔 내 PID */

/* SIGALRM 핸들러: alarm 시간이 다 되면 커널이 이 함수를 호출 -> 메시지 출력 후 강제 종료 */
void timeout(int signal)
{
    printf("[%d] timeout!\n", pid);
    exit(EXIT_FAILURE);
}

int main(int argc, char **argv)
{
    sighandler_t sig_ret;
    int i;

    printf("[%d] running %s\n", pid = getpid(), argv[0]);

    /* SIGALRM이 오면 기본 동작(종료) 대신 timeout()을 실행하도록 등록 */
    sig_ret = signal(SIGALRM, timeout);
    if (sig_ret == SIG_ERR)
    {
        printf("[%d] can't set signal handler\n", pid);
        return EXIT_FAILURE;
    }

    /* 5초 뒤 SIGALRM 예약. 작업은 3초면 끝나므로 여기선 타임아웃 안 남 */
    alarm(5);
    for (i = 0; i < 3; i++)
    {
        printf("[%d] do something %d\n", pid, i);
        sleep(1);
    }

    /* 새로 alarm 호출 시 남은 알람(약 2초)은 취소되고 3초로 재설정.
       작업은 5초 걸리므로 3초째에 timeout()이 호출되어 종료된다 */
    alarm(3);
    for (i = 0; i < 5; i++)
    {
        printf("[%d] do something %d\n", pid, i);
        sleep(1);
    }
    alarm(0); /* 알람 취소 (제시간에 끝났을 때용, 이 예제에선 도달 못 함) */

    printf("[%d] terminated\n", pid);

    return EXIT_SUCCESS;
}
