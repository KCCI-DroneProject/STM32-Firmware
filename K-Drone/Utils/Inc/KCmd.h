#pragma once

#include "KDefine.h"

/* args: 명령 이름 뒤의 나머지 문자열 (앞 공백 제거됨, 없으면 "")
   인자가 잘못되면 false를 반환한다. 그러면 KCmd가 usage를 출력한다. */
typedef bool (*KCmdHandler)(const char *args);

typedef void (*KCmdRepeatHandler)(void);

/* 직접 만들지 말고 K_COMMAND, K_COMMAND_GROUP을 쓴다. */
typedef struct KCmdItem
{
    const char *group;
    const char *name;
    const char *usage;   /* 인자 형식, 인자가 없으면 "" */
    const char *desc;    /* 목록에 표시할 한 줄 설명 */
    KCmdHandler handler; /* 그룹 소개면 NULL */
    struct KCmdItem *next;
} KCmdItem;

// 명령어 제작 시 출력용 함수 (printf와 동일한 형식)
// logger랑 별도로 CLI에 출력할 때 사용한다.
void KCmd_Printf(const char *format, ...) __attribute__((format(printf, 1, 2)));

// 시스템 명령 처리 및 유틸리티
void KCmd_ProcessChar(char c);
/* 반복 출력을 처리한다. KCmd_ProcessChar()와 같은 태스크에서 주기적으로 호출한다. */
void KCmd_Update(void);
/* handler를 periodMs마다 호출한다. 이미 반복 중인 handler면 멈춘다. 터미널이 닫히면 모두 멈춘다.
   K_CMD_REPEAT_COUNT개까지 함께 반복하고, 넘으면 켜지 않고 안내를 출력한다.
   출력 전용이다. 모터 명령을 반복하면 PC가 멈춰도 모터가 계속 돌 수 있다. */
void KCmd_ToggleRepeat(KCmdRepeatHandler handler, uint32_t periodMs);
bool KCmd_NextInt(const char **args, int32_t min, int32_t max, int32_t *value);
/* args에서 공백으로 구분된 단어 하나를 word에 복사하고 args를 그 뒤로 옮긴다.
   단어가 없거나 size - 1자보다 길면 false를 반환하고 args는 그대로 둔다. */
bool KCmd_NextWord(const char **args, char *word, uint8_t size);
/* K_COMMAND, K_COMMAND_GROUP이 main() 전에 호출한다. */
void KCmd_Register(KCmdItem *item);

/* 명령을 정의하면서 등록까지 한다. 바로 뒤에 { 본문 }을 쓴다. 입력 형식은 "<Group> <Name> <Usage>"다.
   Name을 비우면 "<Group>"만 입력했을 때 호출된다. 이때는 인자를 받을 수 없다.
   K_COMMAND_GROUP은 그룹 소개로, 그룹마다 한 번 쓴다. 둘 다 끝에 세미콜론을 붙이지 않는다.
   Release에서는 등록하지 않으므로 컴파일러가 쓰이지 않는 본문을 지운다. */
#if K_DEBUG
#define K_COMMAND_GROUP(Group, Desc)                                                                                   \
    __attribute__((constructor)) static void Register_##Group(void)                                                    \
    {                                                                                                                  \
        static KCmdItem item = {#Group, "<command>", "", Desc, NULL, NULL};                                            \
        KCmd_Register(&item);                                                                                          \
    }
#define K_COMMAND(Group, Name, Usage, Desc)                                                                            \
    static bool Cmd_##Group##_##Name(const char *args);                                                                \
    __attribute__((constructor)) static void Register_##Group##_##Name(void)                                           \
    {                                                                                                                  \
        static KCmdItem item = {#Group, #Name, Usage, Desc, Cmd_##Group##_##Name, NULL};                               \
        KCmd_Register(&item);                                                                                          \
    }                                                                                                                  \
    static bool Cmd_##Group##_##Name(__attribute__((unused)) const char *args)
#else
#define K_COMMAND_GROUP(Group, Desc)
#define K_COMMAND(Group, Name, Usage, Desc)                                                                            \
    __attribute__((unused)) static bool Cmd_##Group##_##Name(__attribute__((unused)) const char *args)
#endif
