#include <stdio.h>
#include <unistd.h>

int main()
{
    while (1)
    {
        printf("hello p2\n");
        fflush(stdout);
        sleep(10);
    }
}