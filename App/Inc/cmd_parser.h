/**
 * @file    cmd_parser.h
 * @brief   Live tuning commands over UART: line framing + command parsing.
 *
 * Pure C (no HAL / RTOS), so it can be unit-tested on a PC.
 *
 * Two parts:
 *  1. Line assembler (Cmd_LineBuf_t): feed it received bytes one at a time, in
 *     any chunk sizes; it reports each complete line ending in '\n'
 *     ('\r' is ignored, so "\r\n" works too).
 *  2. Line parser (Cmd_ParseLine): turns one line into a Cmd_t.
 *
 * Supported commands (keyword, one space-separated number, nothing else):
 *   kp <val>      proportional gain   [1/deg]        0 <= val <= CMD_GAIN_MAX
 *   ki <val>      integral gain       [1/(deg*s)]    0 <= val <= CMD_GAIN_MAX
 *   kd <val>      derivative gain     [s/deg]        0 <= val <= CMD_GAIN_MAX
 *   t <deg>       target angle        [deg]          CMD_TARGET_MIN..CMD_TARGET_MAX
 *   rate <deg_s>  target ramp rate    [deg/s]        0 (raw step) .. CMD_RATE_MAX
 * Keywords are case-insensitive. Leading/trailing spaces and tabs are allowed.
 *
 * Invalid input is rejected with a status code and leaves *out untouched:
 * unknown keyword, missing / extra token, non-numeric or non-finite number,
 * value out of range, over-long line.
 */
#ifndef CMD_PARSER_H
#define CMD_PARSER_H

#include <stdbool.h>
#include <stddef.h>

#define CMD_LINE_MAX     64U       /**< Longest accepted line, excluding '\n' [chars]. */
#define CMD_GAIN_MAX     100.0f    /**< Upper bound for kp / ki / kd. */
#define CMD_TARGET_MIN  -60.0f     /**< Lowest accepted target [deg] (limit switch is at -75). */
#define CMD_TARGET_MAX   60.0f     /**< Highest accepted target [deg] (limit switch is at +75). */
#define CMD_RATE_MAX    360.0f     /**< Highest accepted ramp rate [deg/s]. */

/** Which command a line contained. */
typedef enum {
    CMD_KP = 0,       /**< set proportional gain */
    CMD_KI,           /**< set integral gain */
    CMD_KD,           /**< set derivative gain */
    CMD_TARGET,       /**< set target angle [deg] */
    CMD_RATE          /**< set ramp rate [deg/s], 0 = raw step */
} Cmd_Type_t;

/** One parsed command. */
typedef struct {
    Cmd_Type_t type;  /**< which command */
    float      value; /**< its number, in the unit listed above */
} Cmd_t;

/** Result of parsing a line. */
typedef enum {
    CMD_OK = 0,           /**< valid command written to *out */
    CMD_ERR_NULL,         /**< line or out was NULL */
    CMD_ERR_EMPTY,        /**< blank line (not an error for the user, just nothing to do) */
    CMD_ERR_UNKNOWN,      /**< keyword not recognised */
    CMD_ERR_SYNTAX,       /**< missing number or extra tokens */
    CMD_ERR_NUMBER,       /**< not a valid finite number */
    CMD_ERR_RANGE,        /**< number outside the allowed range */
    CMD_ERR_TOO_LONG      /**< line longer than CMD_LINE_MAX */
} Cmd_Status_t;

/** Byte-stream to line assembler. Treat fields as private. */
typedef struct {
    char   buf[CMD_LINE_MAX + 1U];  /**< current line, NUL-terminated when complete */
    size_t len;                     /**< characters stored so far */
    bool   overflow;                /**< current line exceeded CMD_LINE_MAX */
} Cmd_LineBuf_t;

/**
 * @brief  Empty the line assembler.
 * @param  lb  Assembler. Does nothing if NULL.
 */
void Cmd_LineBufInit(Cmd_LineBuf_t* lb);

/**
 * @brief  Feed one received byte.
 * @param  lb  Assembler.
 * @param  c   The byte.
 * @return CMD_OK when c was '\n' and a complete line is ready in lb->buf
 *         (valid until the next call), CMD_ERR_TOO_LONG when c was '\n' but
 *         the line overflowed (it is discarded), CMD_ERR_EMPTY otherwise
 *         (no line ready yet), CMD_ERR_NULL if lb is NULL.
 */
Cmd_Status_t Cmd_LineBufPush(Cmd_LineBuf_t* lb, char c);

/**
 * @brief  Parse one line (without the '\n').
 * @param  line  NUL-terminated text, e.g. "kp 0.05".
 * @param  out   Where to write the command; only written on CMD_OK.
 * @return CMD_OK or an error code (see Cmd_Status_t).
 */
Cmd_Status_t Cmd_ParseLine(const char* line, Cmd_t* out);

/**
 * @brief  Short human-readable name for a status (for UART replies / logs).
 * @param  st  Status code.
 * @return Static string, never NULL.
 */
const char* Cmd_StatusString(Cmd_Status_t st);

#endif /* CMD_PARSER_H */
