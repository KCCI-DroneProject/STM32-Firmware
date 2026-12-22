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

// 명령어 제작 시 출력용 함수 (printf와 동일한 형식)
// logger랑 별도로 CLI에 출력할 때 사용한다.
void KCmd_Printf(const char *format, ...) __attribute__((format(printf, 1, 2)));

// 시스템 명령 처리 및 유틸리티
void KCmd_ProcessChar(char c);
bool KCmd_NextInt(const char **args, int32_t min, int32_t max, int32_t *value);
/* args에서 공백으로 구분된 단어 하나를 word에 복사하고 args를 그 뒤로 옮긴다.
   단어가 없거나 size - 1자보다 길면 false를 반환하고 args는 그대로 둔다. */
bool KCmd_NextWord(const char **args, char *word, uint8_t size);
