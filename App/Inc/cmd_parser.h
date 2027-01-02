#ifndef CMD_PARSER_H
#define CMD_PARSER_H

/**
 * @file cmd_parser.h
 * @brief Turns received UART bytes into checked tuning commands. Pure C, with no
 *        hardware or RTOS dependencies.
 *
 * One command per line, ended by '\n'. A '\r' before it is allowed. Names are
 * lower case.
 *
 *   kp <val>    proportional gain, >= 0
 *   ki <val>    integral gain, >= 0
 *   kd <val>    derivative gain, >= 0
 *   t <deg>     target angle [deg], from -CMD_TARGET_MAX_DEG to +CMD_TARGET_MAX_DEG
 *   rate <val>  target speed limit [deg/s], >= 0. 0 means a raw step.
 *
 * This module only checks commands. It never applies them, so the task that owns
 * the controller stays the only one that changes it.
 *
 * Not thread-safe: one task must own the CMD_Parser_t.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define CMD_LINE_MAX       32U   /**< Line buffer size [bytes], including the final '\0' */
#define CMD_TARGET_MAX_DEG 60.0f /**< Largest target [deg]. The limit switch is at 75 deg. */

typedef enum {
    CMD_KP,
    CMD_KI,
    CMD_KD,
    CMD_TARGET,
    CMD_RATE
} CMD_Type_t;

/** One valid command. */
typedef struct {
    CMD_Type_t type;
    float      value; /**< Unit depends on type, see the list above */
} CMD_t;

typedef enum {
    CMD_RESULT_NONE,   /**< The line is not complete yet, or it was empty */
    CMD_RESULT_OK,     /**< A valid command was written to out */
    CMD_RESULT_INVALID /**< A complete line was rejected */
} CMD_Result_t;

/** Collects bytes until a line is complete. Treat the fields as private. */
typedef struct {
    char   line[CMD_LINE_MAX];
    size_t len;
    bool   bad; /**< Line is too long or has a '\0' in it: reject it at '\n' */
} CMD_Parser_t;

/**
 * @brief Checks one complete line.
 * @param line Text that ends with '\0', without the '\n'.
 * @param out  Receives the command. Unchanged if the line is rejected.
 * @return true if valid. false if a pointer is NULL, the name is unknown, the
 *         value is missing, not a finite number or out of range, or if there is
 *         extra text after the value.
 */
bool CMD_ParseLine(const char* line, CMD_t* out);

/**
 * @brief Clears the line buffer. Call it once before the first CMD_PushByte().
 * @param parser NULL is ignored.
 */
void CMD_Reset(CMD_Parser_t* parser);

/**
 * @brief Adds one received byte. Call it for every byte, in order, so it does not
 *        matter how the UART splits or joins the lines.
 *
 * A line of CMD_LINE_MAX characters or more is rejected as a whole. The next line
 * is read normally.
 *
 * @param parser Parser state.
 * @param byte   Received byte.
 * @param out    Receives the command. Changed only on CMD_RESULT_OK.
 * @return See CMD_Result_t. CMD_RESULT_INVALID if a pointer is NULL.
 */
CMD_Result_t CMD_PushByte(CMD_Parser_t* parser, uint8_t byte, CMD_t* out);

#endif /* CMD_PARSER_H */
