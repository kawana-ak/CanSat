#include <pigpio.h>
#include <stdio.h>

int main()
{
    printf("pigpio version = %d\n", gpioVersion());

    int ret = gpioInitialise();

    printf("ret = %d\n", ret);

    if(ret >= 0)
        gpioTerminate();
}
