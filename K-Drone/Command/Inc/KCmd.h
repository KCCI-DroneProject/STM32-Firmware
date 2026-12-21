#pragma once

#define K_CMD_COUNT(commands) ((uint8_t)(sizeof(commands) / sizeof((commands)[0])))

/* args: 명령 이름 뒤의 나머지 문자열 (앞 공백 제거됨, 없으면 "")
   인자가 잘못되면 false를 반환한다. 그러면 KCmd가 usage를 출력한다. */
typedef bool (*KCmdHandler)(const char *args);

typedef struct KCmd KCmd;

/* "sys", "imu"처럼 관련 명령을 묶은 단위. "<그룹> <명령> <인자>"로 입력한다. */
typedef struct
{
    const char *name;
    const char *desc;
    const KCmd *commands;
    uint8_t commandCount;
} KCmdGroup;

typedef KCmdGroup (*KCmdGroupGetter)(void);

/* handler와 subGroup 중 하나만 채우고 나머지는 NULL로 둔다. */
struct KCmd
{
    const char *name;
    const char *usage; /* 인자 형식, 인자가 없으면 "", 하위 그룹이면 "<command>" */
    const char *desc;  /* 목록에 표시할 한 줄 설명 */
    KCmdHandler handler;
    KCmdGroupGetter subGroup;
};

/* 받은 글자를 한 줄로 모아 줄바꿈이 오면 명령을 실행한다. 태스크 하나에서만 호출한다.
   에코와 응답은 KCmd_Printf()로 나간다. */
void KCmd_ProcessChar(char c);

/* CLI 응답을 바로 출력한다. 줄바꿈(\r\n)은 직접 넣는다.
   전송이 끝날 때까지 기다리므로 명령 핸들러에서만 쓴다. 다른 태스크에서는 KLOG_*를 쓴다. */
void KCmd_Printf(const char *format, ...) __attribute__((format(printf, 1, 2)));

/* 다음 인자를 정수로 읽고 args를 그 뒤로 옮긴다.
   인자가 없거나, 숫자가 아니거나, min~max를 벗어나면 false를 반환하고 value는 바꾸지 않는다. */
bool KCmd_NextInt(const char **args, int32_t min, int32_t max, int32_t *value);
