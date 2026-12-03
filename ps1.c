#include <stdio.h>
#include <unistd.h>

int main()
{
    while (1)
    {
        printf("hello p1\n");
        fflush(stdout);
        sleep(10);
    }
}