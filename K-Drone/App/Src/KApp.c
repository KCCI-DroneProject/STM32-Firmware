#include "KDefine.h"
#include "KApp.h"

void KApp_Init(void)
{
}

void KApp_Update(void)
{
}

void KApp_DeInit(void)
{
}

void KApp_Run(void)
{
    KApp_Init();
    
    while(1)
    {
        KApp_Update();
    }

    KApp_DeInit();
}

