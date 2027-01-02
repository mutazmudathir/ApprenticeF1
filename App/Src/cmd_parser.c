#include "cmd_parser.h"

#include <float.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

typedef struct {
    const char* name;
    CMD_Type_t  type;
    float       min;
    float       max;
} CommandRule_t;

static const CommandRule_t RULES[] = {
    { "kp",   CMD_KP,     0.0f,                FLT_MAX            },
    { "ki",   CMD_KI,     0.0f,                FLT_MAX            },
    { "kd",   CMD_KD,     0.0f,                FLT_MAX            },
    { "t",    CMD_TARGET, -CMD_TARGET_MAX_DEG, CMD_TARGET_MAX_DEG },
    { "rate", CMD_RATE,   0.0f,                FLT_MAX            },
};

static const char* skip_spaces(const char* s) {
    while (*s == ' ' || *s == '\t') {
        s++;
    }
    return s;
}

static const CommandRule_t* find_rule(const char* name, size_t len) {
    for (size_t k = 0U; k < sizeof(RULES) / sizeof(RULES[0]); ++k) {
        if (strlen(RULES[k].name) == len && strncmp(RULES[k].name, name, len) == 0) {
            return &RULES[k];
        }
    }
    return NULL;
}

bool CMD_ParseLine(const char* line, CMD_t* out) {
    if (!line || !out) {
        return false;
    }

    /* 1. The name: it must be in the table */
    const char*          name = skip_spaces(line);
    size_t               len  = strcspn(name, " \t");
    const CommandRule_t* rule = find_rule(name, len);
    if (!rule) {
        return false;
    }

    /* 2. The value: there must be a number, with nothing after it */
    const char* text  = skip_spaces(name + len);
    char*       end   = NULL;
    float       value = strtof(text, &end);
    if (end == text || *skip_spaces(end) != '\0') {
        return false;
    }

    /* 3. The range: also rejects "nan" and "inf", which strtof accepts */
    if (!isfinite(value) || value < rule->min || value > rule->max) {
        return false;
    }

    out->type  = rule->type;
    out->value = value;
    return true;
}

void CMD_Reset(CMD_Parser_t* parser) {
    if (parser) {
        parser->len = 0U;
        parser->bad = false;
    }
}

CMD_Result_t CMD_PushByte(CMD_Parser_t* parser, uint8_t byte, CMD_t* out) {
    if (!parser || !out) {
        return CMD_RESULT_INVALID;
    }

    if (byte != '\n') {
        if (byte == '\0' || parser->len >= CMD_LINE_MAX - 1U) {
            parser->bad = true;
        } else {
            parser->line[parser->len++] = (char)byte;
        }
        return CMD_RESULT_NONE;
    }

    /* End of the line: check it, then start a new one */
    if (parser->len > 0U && parser->line[parser->len - 1U] == '\r') {
        parser->len--;
    }
    parser->line[parser->len] = '\0';

    CMD_Result_t result;
    if (parser->bad) {
        result = CMD_RESULT_INVALID;
    } else if (*skip_spaces(parser->line) == '\0') {
        result = CMD_RESULT_NONE;
    } else {
        result = CMD_ParseLine(parser->line, out) ? CMD_RESULT_OK : CMD_RESULT_INVALID;
    }
    CMD_Reset(parser);
    return result;
}
