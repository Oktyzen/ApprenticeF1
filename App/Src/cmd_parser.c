/**
 * @file    cmd_parser.c
 * @brief   Live tuning command framing and parsing. See cmd_parser.h.
 */
#include "cmd_parser.h"

#include <ctype.h>
#include <errno.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

void Cmd_LineBufInit(Cmd_LineBuf_t* lb) {
    if (lb == NULL) {
        return;
    }
    lb->len      = 0U;
    lb->overflow = false;
    lb->buf[0]   = '\0';
}

Cmd_Status_t Cmd_LineBufPush(Cmd_LineBuf_t* lb, char c) {
    if (lb == NULL) {
        return CMD_ERR_NULL;
    }
    if (c == '\r') {
        return CMD_ERR_EMPTY;                      /* ignore CR of CRLF */
    }
    if (c == '\n') {
        bool overflowed = lb->overflow;
        lb->buf[lb->len] = '\0';
        lb->len      = 0U;                         /* ready for the next line */
        lb->overflow = false;
        return overflowed ? CMD_ERR_TOO_LONG : CMD_OK;
    }
    if (lb->len < CMD_LINE_MAX) {
        lb->buf[lb->len++] = c;
    } else {
        lb->overflow = true;                       /* keep discarding until '\n' */
    }
    return CMD_ERR_EMPTY;
}

/* Skip spaces and tabs. */
static const char* skip_ws(const char* p) {
    while ((*p == ' ') || (*p == '\t')) {
        p++;
    }
    return p;
}

/* Case-insensitive compare of the first n chars of s with keyword kw. */
static bool word_is(const char* s, size_t n, const char* kw) {
    if (strlen(kw) != n) {
        return false;
    }
    for (size_t k = 0U; k < n; ++k) {
        if (tolower((unsigned char)s[k]) != kw[k]) {
            return false;
        }
    }
    return true;
}

Cmd_Status_t Cmd_ParseLine(const char* line, Cmd_t* out) {
    if ((line == NULL) || (out == NULL)) {
        return CMD_ERR_NULL;
    }
    if (strlen(line) > CMD_LINE_MAX) {
        return CMD_ERR_TOO_LONG;
    }

    /* keyword */
    const char* p = skip_ws(line);
    if (*p == '\0') {
        return CMD_ERR_EMPTY;
    }
    const char* kw = p;
    while ((*p != '\0') && (*p != ' ') && (*p != '\t')) {
        p++;
    }
    size_t kw_len = (size_t)(p - kw);

    Cmd_Type_t type;
    float      lo;
    float      hi;
    if (word_is(kw, kw_len, "kp"))        { type = CMD_KP;     lo = 0.0f;           hi = CMD_GAIN_MAX;   }
    else if (word_is(kw, kw_len, "ki"))   { type = CMD_KI;     lo = 0.0f;           hi = CMD_GAIN_MAX;   }
    else if (word_is(kw, kw_len, "kd"))   { type = CMD_KD;     lo = 0.0f;           hi = CMD_GAIN_MAX;   }
    else if (word_is(kw, kw_len, "t"))    { type = CMD_TARGET; lo = CMD_TARGET_MIN; hi = CMD_TARGET_MAX; }
    else if (word_is(kw, kw_len, "rate")) { type = CMD_RATE;   lo = 0.0f;           hi = CMD_RATE_MAX;   }
    else {
        return CMD_ERR_UNKNOWN;
    }

    /* number */
    p = skip_ws(p);
    if (*p == '\0') {
        return CMD_ERR_SYNTAX;                     /* keyword without a value */
    }
    char* end = NULL;
    errno = 0;
    float value = strtof(p, &end);
    if ((end == p) || (errno == ERANGE) || !isfinite(value)) {
        return CMD_ERR_NUMBER;
    }
    if ((*end != '\0') && (*end != ' ') && (*end != '\t')) {
        return CMD_ERR_NUMBER;                     /* e.g. "0.5abc" */
    }

    /* nothing else allowed after the number */
    if (*skip_ws(end) != '\0') {
        return CMD_ERR_SYNTAX;
    }

    if ((value < lo) || (value > hi)) {
        return CMD_ERR_RANGE;
    }

    out->type  = type;
    out->value = value;
    return CMD_OK;
}

const char* Cmd_StatusString(Cmd_Status_t st) {
    switch (st) {
        case CMD_OK:           return "ok";
        case CMD_ERR_NULL:     return "null";
        case CMD_ERR_EMPTY:    return "empty";
        case CMD_ERR_UNKNOWN:  return "unknown command";
        case CMD_ERR_SYNTAX:   return "syntax";
        case CMD_ERR_NUMBER:   return "bad number";
        case CMD_ERR_RANGE:    return "out of range";
        case CMD_ERR_TOO_LONG: return "line too long";
        default:               return "?";
    }
}
