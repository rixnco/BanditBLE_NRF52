#include "Cli.h"

Cli::Cli(uint8_t historyDepth, uint16_t cmdMaxLen, CliCmdHandler& handler,
         const char* prompt, const char* banner)
  : m_io(nullptr), m_handler(handler), m_prompt(prompt), m_banner(banner),
    m_state(ERROR), m_clearScreen(true), m_ignoreNextLf(false), m_connectTime(0),
    m_escParamLen(0),
    m_queries(0), m_queryCount(0), m_queryTime(0), m_queryIdx(0),
    m_cmd(nullptr), m_cmdIdx(0), m_cmdLen(0), m_cmdMaxLen(cmdMaxLen),
    m_historySize(historyDepth + 1), m_historyHead(0), m_historyCount(0), m_historyIdx(0),
    m_screenW(0), m_screenH(0), m_startX(0), m_startY(0), m_shownIdx(0) {
  m_escParam[0] = 0;
  m_cmd = (char*)calloc(m_historySize + 1, m_cmdMaxLen + 1);
}

Cli::~Cli() {
  free(m_cmd);
}

bool Cli::begin(Stream* io, bool clearScreen) {
  if (m_io != nullptr || m_cmd == nullptr) return false;
  m_io = io;
  m_clearScreen = clearScreen;
  m_state = RESET;
  return true;
}

void Cli::reset() {
  if (m_io == nullptr) return;
  if (m_state != RESET) m_clearScreen = true;
  m_state = RESET;
  discardInput();
}

// What is waiting in the input, not more: a host that keeps sending must not
// block the loop.
void Cli::discardInput() {
  for (int n = m_io->available(); n > 0; --n) m_io->read();
}

void Cli::update() {
  if (m_io == nullptr) return;

  // Bytes received before the terminal was opened (other programs may probe
  // the serial port) or while it opens are not for us.
  if (m_state == RESET) {
    m_connectTime = millis();
    m_queryCount = 0;
    m_state = CONNECTING;
  }

  if (m_state == CONNECTING) {
    discardInput();
    if (millis() - m_connectTime < CLI_CONNECT_DELAY_MS) return;
    if (m_clearScreen) m_io->print("\033[H\033[J");
    m_io->print(m_banner);
    m_state = INIT;
  }

  if (m_state == INIT) startLine();

  // A command ends the loop: the next line starts at the next update()
  while (m_state >= IDLE && m_io->available()) handleChar((char)m_io->read());
}

// New prompt with an empty command
void Cli::startLine() {
  m_cmd[0] = 0;
  m_cmdIdx = m_cmdLen = 0;
  m_historyIdx = 0;
  m_shownIdx = 0;
  m_startX = m_startY = 0;       // unknown until the terminal answers

  m_io->print("\033[G");         // cursor to the left side
  m_io->print(m_prompt);
  m_io->print("\033[J");         // clear to the end of the screen
  m_io->print("\033[s");         // save the cursor position
  m_io->print("\033[999;999H");  // bottom right corner: its position is the screen size
  query(QUERY_SIZE);
  m_io->print("\033[u");         // restore the cursor position
  query(QUERY_POSITION);
  m_io->flush();
  m_state = IDLE;
}

void Cli::query(Query type) {
  const uint32_t now = millis();
  if (m_queryCount && now - m_queryTime > CLI_ANSWER_TIMEOUT_MS) m_queryCount = 0;
  m_queryTime = now;

  if (m_queryCount >= 16) return;   // the answers to come are too old to be useful
  if (m_queryCount == 0) m_queries = 0;
  m_queries |= (uint16_t)type << m_queryCount;
  ++m_queryCount;
  if (type == QUERY_POSITION) m_queryIdx = m_shownIdx;
  m_io->print("\033[6n");
}

void Cli::handleChar(char c) {
  const bool ignoreLf = m_ignoreNextLf;
  m_ignoreNextLf = false;

  switch (m_state) {
    case ESC:
      m_escParamLen = 0;
      m_state = (c == '[') ? CSI : (c == 'O') ? SS3 : IDLE;
      return;

    case SS3:           // arrows, Home and End on some terminals
      m_state = IDLE;
      m_escParam[0] = 0;
      handleKey(c);
      return;

    case CSI:
      if (c >= 0x20 && c <= 0x3F) {   // parameters
        if (m_escParamLen < CLI_ESC_PARAM_MAX_LEN) m_escParam[m_escParamLen++] = c;
        return;
      }
      m_state = IDLE;
      m_escParam[m_escParamLen] = 0;
      handleKey(c);
      return;

    default:
      break;
  }

  switch (c) {
    case '\033':
      m_state = ESC;
      break;
    case 0x7F:          // sent by the Backspace key of most terminals
    case 0x08:
      if (m_cmdIdx > 0) {
        moveTo(m_cmdIdx - 1);
        deleteChar();
      }
      break;
    case '\n':
      if (!ignoreLf) handleEnter();
      break;
    case '\r':
      m_ignoreNextLf = true;
      handleEnter();
      break;
    case '\t':
      insertChar(' ');
      break;
    default:
      if (c >= 0x20 && c <= 0x7E) insertChar(c);
      break;
  }
}

void Cli::handleEnter() {
  moveTo(m_cmdLen);
  m_io->print("\r\n");
  m_io->flush();
  m_state = INIT;

  // Trim spaces
  while (m_cmdLen && m_cmd[m_cmdLen - 1] == ' ') m_cmd[--m_cmdLen] = 0;
  const char* cmd = m_cmd;
  while (*cmd == ' ') ++cmd;
  if (*cmd == 0) return;

  strcpy(historyEntry(0), cmd);
  m_historyHead = (m_historyHead + 1) % m_historySize;
  if (m_historyCount < m_historySize - 1) ++m_historyCount;

  m_handler.process(cmd);
}

// End of an escape sequence
void Cli::handleKey(char final) {
  switch (final) {
    case 'A':   // Up
      if (m_historyIdx < m_historyCount) recallHistory(m_historyIdx + 1);
      break;
    case 'B':   // Down
      if (m_historyIdx > 0) recallHistory(m_historyIdx - 1);
      break;
    case 'C':   // Right
      if (m_cmdIdx < m_cmdLen) moveTo(m_cmdIdx + 1);
      break;
    case 'D':   // Left
      if (m_cmdIdx > 0) moveTo(m_cmdIdx - 1);
      break;
    case 'H':   // Home
      moveTo(0);
      break;
    case 'F':   // End
      moveTo(m_cmdLen);
      break;
    case 'R':
      handlePosition();
      break;
    case '~':
      switch (atoi(m_escParam)) {
        case 1: case 7: moveTo(0); break;                     // Home
        case 4: case 8: moveTo(m_cmdLen); break;              // End
        case 3: deleteChar(); break;                          // Delete
        case 5: recallHistory(m_historyCount); break;         // Page Up
        case 6: recallHistory(0); break;                      // Page Down
      }
      break;
    default:
      break;
  }
}

// Answer to query(): "row;column"
void Cli::handlePosition() {
  char* end;
  const long y = strtol(m_escParam, &end, 10);
  const long x = (*end == ';') ? strtol(end + 1, nullptr, 10) : 0;
  if (x <= 0 || y <= 0 || m_queryCount == 0) return;   // F3 key on some terminals

  const bool isSize = (m_queries & 1) == QUERY_SIZE;
  m_queries >>= 1;
  --m_queryCount;

  if (isSize) {
    m_screenW = x;
    m_screenH = y;
    return;
  }
  // Only the last position is that of the current line
  if (m_queryCount || m_screenW == 0) return;

  int16_t startX = x - m_queryIdx;
  int16_t startY = y;
  while (startX < 1) {
    startX += m_screenW;
    --startY;
  }
  m_startX = startX;
  m_startY = startY;
  if (m_cmdLen) updateCursor();   // typed before the answer
}

void Cli::insertChar(char c) {
  if (m_cmdLen >= m_cmdMaxLen) return;
  memmove(&m_cmd[m_cmdIdx + 1], &m_cmd[m_cmdIdx], m_cmdLen - m_cmdIdx + 1);
  m_cmd[m_cmdIdx] = c;
  ++m_cmdLen;
  printFrom(m_cmdIdx);
  moveTo(m_cmdIdx + 1);
}

// Deletes the character under the cursor
void Cli::deleteChar() {
  if (m_cmdIdx >= m_cmdLen) return;
  memmove(&m_cmd[m_cmdIdx], &m_cmd[m_cmdIdx + 1], m_cmdLen - m_cmdIdx);
  --m_cmdLen;
  printFrom(m_cmdIdx);
  m_io->print("\033[J");
  moveTo(m_cmdIdx);
}

char* Cli::historyEntry(uint8_t idx) {
  const uint8_t t = (m_historyHead + m_historySize - idx) % m_historySize;
  return &m_cmd[(t + 1) * (m_cmdMaxLen + 1)];
}

// Replaces the command line by entry idx of the history: 1 is the last command,
// m_historyCount the oldest one, 0 the line that was being typed.
void Cli::recallHistory(uint8_t idx) {
  if (idx == m_historyIdx) return;
  if (m_historyIdx == 0) strcpy(historyEntry(0), m_cmd);
  m_historyIdx = idx;

  moveTo(0);
  m_io->print("\033[J");
  strcpy(m_cmd, historyEntry(idx));
  m_cmdLen = strlen(m_cmd);
  m_cmdIdx = m_cmdLen;
  if (positionKnown()) {
    updateCursor();               // scrolls if needed
    m_cmdIdx = 0;
    updateCursor();
    m_cmdIdx = m_cmdLen;
  }
  printFrom(0);
  moveTo(m_cmdLen);
}

// Prints the command from idx, where the terminal's cursor already is
void Cli::printFrom(uint16_t idx) {
  m_io->write((const uint8_t*)&m_cmd[idx], m_cmdLen - idx);
  m_shownIdx = m_cmdLen;
}

void Cli::moveTo(uint16_t idx) {
  m_cmdIdx = idx;
  updateCursor();
  m_io->flush();
}

// Moves the terminal's cursor to m_cmdIdx
void Cli::updateCursor() {
  if (!positionKnown()) {
    // The terminal has not given its position (some never do): move from where
    // the cursor is. Right as long as the command fits on a line.
    if (m_cmdIdx > m_shownIdx)      m_io->printf("\033[%uC", m_cmdIdx - m_shownIdx);
    else if (m_cmdIdx < m_shownIdx) m_io->printf("\033[%uD", m_shownIdx - m_cmdIdx);
    m_shownIdx = m_cmdIdx;
    return;
  }
  m_shownIdx = m_cmdIdx;

  // Last cell in use. At the end of the command it is the cursor's, which may be
  // on a row of its own.
  const uint16_t last = (m_cmdIdx < m_cmdLen) ? m_cmdLen - 1 : m_cmdLen;
  const int16_t endY = m_startY + (m_startX - 1 + last) / m_screenW;
  const int16_t over = endY - (int16_t)m_screenH;
  if (over > 0) {
    m_startY -= over;
    // Text that goes on the next row has already scrolled the screen, the cursor has not
    if (m_cmdIdx == m_cmdLen) m_io->printf("\033[%dS", over);
  }

  const uint16_t cell = m_startX - 1 + m_cmdIdx;
  m_io->printf("\033[%d;%dH", m_startY + cell / m_screenW, 1 + cell % m_screenW);
}

// Clears the prompt and the command. The cursor is left where the prompt was.
void Cli::hideLine() {
  const uint16_t cell = strlen(m_prompt) + m_shownIdx;
  const uint16_t rows = m_screenW ? cell / m_screenW : 0;
  if (rows) m_io->printf("\033[%uA", rows);
  m_io->print("\r\033[J");
}

// Prints the prompt and the command again, from the left side of an empty row
void Cli::showLine() {
  const uint16_t start = strlen(m_prompt);

  m_io->print(m_prompt);
  printFrom(0);
  if (m_screenW) {
    // The cursor stays on the last column of a full row until the next character
    if ((start + m_cmdLen) % m_screenW == 0) m_io->print(" \r");

    const uint16_t cell = start + m_cmdIdx;
    const uint16_t rows = (start + m_cmdLen) / m_screenW - cell / m_screenW;
    if (rows) m_io->printf("\033[%uA", rows);
    m_io->printf("\033[%uG", 1 + cell % m_screenW);
    m_shownIdx = m_cmdIdx;
  } else {
    updateCursor();
  }

  m_startX = m_startY = 0;       // moved: unknown until the terminal answers
  query(QUERY_POSITION);
  m_io->flush();
}
