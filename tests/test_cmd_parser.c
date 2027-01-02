/* tests/test_cmd_parser.c - unit tests for the live tuning command parser. */
#include "cmd_parser.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static int s_tests_run = 0;
static int s_failures  = 0;

#define CHECK(cond)                                                               \
    do {                                                                          \
        if (!(cond)) {                                                            \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);       \
            s_failures++;                                                         \
            return;                                                               \
        }                                                                         \
    } while (0)

#define RUN_TEST(fn)                                                              \
    do {                                                                          \
        s_tests_run++;                                                            \
        fn();                                                                     \
    } while (0)

static int approx_eq(float a, float b) {
    return fabsf(a - b) < 1e-5f;
}

static void test_valid_commands(void) {
    Cmd_t c;
    CHECK(Cmd_ParseLine("kp 0.05", &c) == CMD_OK);   CHECK(c.type == CMD_KP);     CHECK(approx_eq(c.value, 0.05f));
    CHECK(Cmd_ParseLine("ki 0.2", &c) == CMD_OK);    CHECK(c.type == CMD_KI);     CHECK(approx_eq(c.value, 0.2f));
    CHECK(Cmd_ParseLine("kd 0.003", &c) == CMD_OK);  CHECK(c.type == CMD_KD);     CHECK(approx_eq(c.value, 0.003f));
    CHECK(Cmd_ParseLine("t 45", &c) == CMD_OK);      CHECK(c.type == CMD_TARGET); CHECK(approx_eq(c.value, 45.0f));
    CHECK(Cmd_ParseLine("t -45", &c) == CMD_OK);     CHECK(c.type == CMD_TARGET); CHECK(approx_eq(c.value, -45.0f));
    CHECK(Cmd_ParseLine("rate 0", &c) == CMD_OK);    CHECK(c.type == CMD_RATE);   CHECK(approx_eq(c.value, 0.0f));
    CHECK(Cmd_ParseLine("rate 60", &c) == CMD_OK);   CHECK(c.type == CMD_RATE);   CHECK(approx_eq(c.value, 60.0f));
}

static void test_whitespace_case_and_formats(void) {
    Cmd_t c;
    CHECK(Cmd_ParseLine("   kp    1.5   ", &c) == CMD_OK); CHECK(approx_eq(c.value, 1.5f));
    CHECK(Cmd_ParseLine("\tKD\t2e-3", &c) == CMD_OK);      CHECK(c.type == CMD_KD); CHECK(approx_eq(c.value, 0.002f));
    CHECK(Cmd_ParseLine("T +30", &c) == CMD_OK);           CHECK(approx_eq(c.value, 30.0f));
    CHECK(Cmd_ParseLine("Rate .5", &c) == CMD_OK);         CHECK(approx_eq(c.value, 0.5f));
    CHECK(Cmd_ParseLine("t 60", &c) == CMD_OK);            /* inclusive limits */
    CHECK(Cmd_ParseLine("t -60", &c) == CMD_OK);
}

static void test_invalid_rejected(void) {
    Cmd_t c = { .type = CMD_KP, .value = 123.0f };
    CHECK(Cmd_ParseLine("", &c) == CMD_ERR_EMPTY);
    CHECK(Cmd_ParseLine("    ", &c) == CMD_ERR_EMPTY);
    CHECK(Cmd_ParseLine("kx 1", &c) == CMD_ERR_UNKNOWN);
    CHECK(Cmd_ParseLine("kpp 1", &c) == CMD_ERR_UNKNOWN);
    CHECK(Cmd_ParseLine("target 10", &c) == CMD_ERR_UNKNOWN);
    CHECK(Cmd_ParseLine("kp", &c) == CMD_ERR_SYNTAX);
    CHECK(Cmd_ParseLine("kp 1 2", &c) == CMD_ERR_SYNTAX);
    CHECK(Cmd_ParseLine("kp abc", &c) == CMD_ERR_NUMBER);
    CHECK(Cmd_ParseLine("kp 0.5abc", &c) == CMD_ERR_NUMBER);
    CHECK(Cmd_ParseLine("kp nan", &c) == CMD_ERR_NUMBER);
    CHECK(Cmd_ParseLine("kp inf", &c) == CMD_ERR_NUMBER);
    CHECK(Cmd_ParseLine("kp 1e99", &c) == CMD_ERR_NUMBER);
    CHECK(Cmd_ParseLine("kp -1", &c) == CMD_ERR_RANGE);
    CHECK(Cmd_ParseLine("kd 1000", &c) == CMD_ERR_RANGE);
    CHECK(Cmd_ParseLine("t 61", &c) == CMD_ERR_RANGE);
    CHECK(Cmd_ParseLine("t -80", &c) == CMD_ERR_RANGE);
    CHECK(Cmd_ParseLine("rate -5", &c) == CMD_ERR_RANGE);
    CHECK(Cmd_ParseLine("rate 1000", &c) == CMD_ERR_RANGE);

    /* *out untouched by every rejection above */
    CHECK(c.type == CMD_KP);
    CHECK(approx_eq(c.value, 123.0f));

    /* NULL safety and over-long line */
    CHECK(Cmd_ParseLine(NULL, &c) == CMD_ERR_NULL);
    CHECK(Cmd_ParseLine("kp 1", NULL) == CMD_ERR_NULL);
    char longline[CMD_LINE_MAX + 10U];
    memset(longline, ' ', sizeof(longline));
    memcpy(longline, "kp 1", 4);
    longline[sizeof(longline) - 1U] = '\0';
    CHECK(Cmd_ParseLine(longline, &c) == CMD_ERR_TOO_LONG);

    CHECK(strcmp(Cmd_StatusString(CMD_ERR_RANGE), "out of range") == 0);
}

/* Feed a string through the assembler; parse every complete line. */
static int feed(Cmd_LineBuf_t* lb, const char* bytes, Cmd_t* got, int max_got, int* too_long) {
    int n = 0;
    for (const char* p = bytes; *p != '\0'; ++p) {
        Cmd_Status_t st = Cmd_LineBufPush(lb, *p);
        if (st == CMD_OK && n < max_got && Cmd_ParseLine(lb->buf, &got[n]) == CMD_OK) {
            n++;
        } else if (st == CMD_ERR_TOO_LONG && too_long) {
            (*too_long)++;
        }
    }
    return n;
}

static void test_chunked_framing(void) {
    Cmd_LineBuf_t lb;
    Cmd_LineBufInit(&lb);
    Cmd_t got[4];
    int   n = 0;

    /* one command split across three chunks */
    n += feed(&lb, "k", got + n, 4 - n, NULL);
    n += feed(&lb, "p 0.", got + n, 4 - n, NULL);
    CHECK(n == 0);                                   /* no newline yet */
    n += feed(&lb, "25\n", got + n, 4 - n, NULL);
    CHECK(n == 1);
    CHECK(got[0].type == CMD_KP);
    CHECK(approx_eq(got[0].value, 0.25f));

    /* two commands in one chunk, with CRLF */
    Cmd_LineBufInit(&lb);
    n = feed(&lb, "t 45\r\nrate 0\r\n", got, 4, NULL);
    CHECK(n == 2);
    CHECK(got[0].type == CMD_TARGET && approx_eq(got[0].value, 45.0f));
    CHECK(got[1].type == CMD_RATE && approx_eq(got[1].value, 0.0f));
}

static void test_framing_overflow_recovers(void) {
    Cmd_LineBuf_t lb;
    Cmd_LineBufInit(&lb);
    Cmd_t got[2];
    int   too_long = 0;

    char junk[CMD_LINE_MAX * 2U + 2U];
    memset(junk, 'x', sizeof(junk) - 2U);
    junk[sizeof(junk) - 2U] = '\n';
    junk[sizeof(junk) - 1U] = '\0';

    int n = feed(&lb, junk, got, 2, &too_long);
    CHECK(n == 0);
    CHECK(too_long == 1);                            /* over-long line discarded */

    n = feed(&lb, "kd 0.01\n", got, 2, &too_long);   /* next line works normally */
    CHECK(n == 1);
    CHECK(got[0].type == CMD_KD && approx_eq(got[0].value, 0.01f));

    CHECK(Cmd_LineBufPush(NULL, 'a') == CMD_ERR_NULL);
    Cmd_LineBufInit(NULL);
}

int main(void) {
    RUN_TEST(test_valid_commands);
    RUN_TEST(test_whitespace_case_and_formats);
    RUN_TEST(test_invalid_rejected);
    RUN_TEST(test_chunked_framing);
    RUN_TEST(test_framing_overflow_recovers);

    if (s_failures != 0) {
        fprintf(stderr, "%d failure(s) across %d test(s)\n", s_failures, s_tests_run);
        return 1;
    }
    printf("OK (%d test groups passed)\n", s_tests_run);
    return 0;
}
