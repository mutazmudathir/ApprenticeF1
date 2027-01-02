#include "cmd_parser.h"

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

static bool parses_to(const char* line, CMD_Type_t type, float value) {
    CMD_t cmd = { CMD_KP, -999.0f };
    return CMD_ParseLine(line, &cmd) && cmd.type == type && cmd.value == value;
}

/* True if the line is rejected and out is left unchanged */
static bool rejects(const char* line) {
    CMD_t cmd = { CMD_RATE, -999.0f };
    return !CMD_ParseLine(line, &cmd) && cmd.type == CMD_RATE && cmd.value == -999.0f;
}

/* Pushes len bytes and counts the results. The last valid command stays in cmd. */
typedef struct {
    int   ok;
    int   invalid;
    CMD_t cmd;
} Feed_t;

static void feed(CMD_Parser_t* parser, Feed_t* f, const char* bytes, size_t len) {
    for (size_t k = 0U; k < len; ++k) {
        CMD_Result_t result = CMD_PushByte(parser, (uint8_t)bytes[k], &f->cmd);
        f->ok      += (result == CMD_RESULT_OK);
        f->invalid += (result == CMD_RESULT_INVALID);
    }
}

static void test_valid_commands(void) {
    CHECK(parses_to("kp 0.05", CMD_KP, 0.05f));
    CHECK(parses_to("ki 0.2", CMD_KI, 0.2f));
    CHECK(parses_to("kd 0", CMD_KD, 0.0f));
    CHECK(parses_to("t -45", CMD_TARGET, -45.0f));
    CHECK(parses_to("rate 90", CMD_RATE, 90.0f));
    CHECK(parses_to("rate 0", CMD_RATE, 0.0f));
    CHECK(parses_to("  kp \t 0.5  ", CMD_KP, 0.5f));
}

static void test_rejects_bad_text(void) {
    CHECK(rejects(""));
    CHECK(rejects("kp"));         /* no value */
    CHECK(rejects("kp "));
    CHECK(rejects("kp abc"));     /* not a number */
    CHECK(rejects("kp 1.2x"));
    CHECK(rejects("t 45 90"));    /* two values */
    CHECK(rejects("hello 5"));    /* unknown name */
    CHECK(rejects("k 5"));
    CHECK(rejects("kpp 5"));
    CHECK(rejects("kp5"));
    CHECK(rejects("45"));
}

static void test_rejects_out_of_range(void) {
    CHECK(rejects("kp -1"));
    CHECK(rejects("ki -0.1"));
    CHECK(rejects("kd -0.1"));
    CHECK(rejects("rate -5"));
    CHECK(rejects("kp nan"));
    CHECK(rejects("kp inf"));
    CHECK(rejects("kp 1e99"));    /* too large for a float */
    CHECK(parses_to("t 60", CMD_TARGET, 60.0f));
    CHECK(parses_to("t -60", CMD_TARGET, -60.0f));
    CHECK(rejects("t 60.1"));
    CHECK(rejects("t -60.1"));
}

static void test_null_pointers(void) {
    CMD_Parser_t parser;
    CMD_t        cmd;
    CMD_Reset(NULL);
    CMD_Reset(&parser);
    CHECK(!CMD_ParseLine(NULL, &cmd));
    CHECK(!CMD_ParseLine("kp 1", NULL));
    CHECK(CMD_PushByte(NULL, 'k', &cmd) == CMD_RESULT_INVALID);
    CHECK(CMD_PushByte(&parser, 'k', NULL) == CMD_RESULT_INVALID);
}

static void test_line_split_into_chunks(void) {
    CMD_Parser_t parser;
    Feed_t       f = { 0 };
    CMD_Reset(&parser);
    feed(&parser, &f, "k", 1U);
    feed(&parser, &f, "p 0.", 4U);
    feed(&parser, &f, "05", 2U);
    CHECK(f.ok == 0 && f.invalid == 0);    /* nothing before the '\n' */
    feed(&parser, &f, "\n", 1U);
    CHECK(f.ok == 1 && f.invalid == 0);
    CHECK(f.cmd.type == CMD_KP && f.cmd.value == 0.05f);
}

static void test_many_lines_in_one_chunk(void) {
    const char*  bytes = "kp 1\r\n\n  \nbad\nt 45\nrate 0";
    CMD_Parser_t parser;
    Feed_t       f = { 0 };
    CMD_Reset(&parser);
    feed(&parser, &f, bytes, strlen(bytes));
    CHECK(f.ok == 2 && f.invalid == 1);    /* empty lines are not errors */
    CHECK(f.cmd.type == CMD_TARGET && f.cmd.value == 45.0f);
    feed(&parser, &f, "\n", 1U);
    CHECK(f.ok == 3 && f.cmd.type == CMD_RATE);
}

static void feed_padded(CMD_Parser_t* parser, Feed_t* f, size_t line_len) {
    feed(parser, f, "kp 1", 4U);
    for (size_t k = 4U; k < line_len; ++k) {
        feed(parser, f, " ", 1U);
    }
    feed(parser, f, "\n", 1U);
}

static void test_line_length_limit(void) {
    CMD_Parser_t parser;
    Feed_t       f = { 0 };
    CMD_Reset(&parser);
    feed_padded(&parser, &f, CMD_LINE_MAX - 1U);    /* just fits */
    CHECK(f.ok == 1 && f.invalid == 0);
    feed_padded(&parser, &f, CMD_LINE_MAX);         /* one too many */
    CHECK(f.ok == 1 && f.invalid == 1);
    feed_padded(&parser, &f, 200U);
    CHECK(f.ok == 1 && f.invalid == 2);
    feed(&parser, &f, "kp 2\n", 5U);                /* the next line works */
    CHECK(f.ok == 2 && f.invalid == 2 && f.cmd.value == 2.0f);
}

static void test_zero_byte_is_rejected(void) {
    CMD_Parser_t parser;
    Feed_t       f = { 0 };
    CMD_Reset(&parser);
    feed(&parser, &f, "kp 1\0junk\n", 10U);
    CHECK(f.ok == 0 && f.invalid == 1);
}

int main(void) {
    RUN_TEST(test_valid_commands);
    RUN_TEST(test_rejects_bad_text);
    RUN_TEST(test_rejects_out_of_range);
    RUN_TEST(test_null_pointers);
    RUN_TEST(test_line_split_into_chunks);
    RUN_TEST(test_many_lines_in_one_chunk);
    RUN_TEST(test_line_length_limit);
    RUN_TEST(test_zero_byte_is_rejected);

    if (s_failures != 0) {
        fprintf(stderr, "%d failure(s) across %d test(s)\n", s_failures, s_tests_run);
        return 1;
    }
    printf("OK (%d test groups passed)\n", s_tests_run);
    return 0;
}
