#ifndef __CLI_H__
#define __CLI_H__

#include <Arduino.h>

// Command line for an ANSI terminal (xterm, PuTTY, Tera Term...): prompt, line
// editing, history. Derived from the Cli of SpeedEditorRemapper.
//
// Keys: Left/Right, Home/End, Backspace, Delete, Up/Down (history),
// Page Up (oldest command), Page Down (back to the line being typed).

#define CLI_CONNECT_DELAY_MS   100   // input thrown away after a connection, before the banner
#define CLI_ANSWER_TIMEOUT_MS  1000  // a terminal that has not answered by then never will
#define CLI_ESC_PARAM_MAX_LEN  16

class CliCmdHandler {
public:
  virtual ~CliCmdHandler() {}
  virtual void process(const char* cmd) = 0;
};

class Cli {
public:
  Cli(uint8_t historyDepth, uint16_t cmdMaxLen, CliCmdHandler& handler,
      const char* prompt, const char* banner);
  ~Cli();

  // clearScreen: clear the terminal before the first banner
  bool begin(Stream* io, bool clearScreen = true);
  void reset();    // no terminal: throws the input away, banner at the next update()
  void update();

  // The prompt is on screen
  bool isReady() const { return m_state >= IDLE; }

  // To print whole lines above the line being typed, when isReady():
  //   hideLine(); io->write(...); showLine();
  void hideLine();
  void showLine();

private:
  enum State { ERROR, RESET, CONNECTING, INIT, IDLE, ESC, SS3, CSI };
  enum Query { QUERY_SIZE = 0, QUERY_POSITION = 1 };

  Stream*        m_io;
  CliCmdHandler& m_handler;
  const char*    m_prompt;
  const char*    m_banner;
  State          m_state;
  bool           m_clearScreen;
  bool           m_ignoreNextLf;
  uint32_t       m_connectTime;

  // Escape sequence being received
  char    m_escParam[CLI_ESC_PARAM_MAX_LEN + 1];
  uint8_t m_escParamLen;

  // Cursor position requests waiting for an answer, the oldest one in bit 0
  uint16_t m_queries;
  uint8_t  m_queryCount;
  uint32_t m_queryTime;
  uint16_t m_queryIdx;      // m_shownIdx when the last position was requested

  // Command line. Its buffers follow m_cmd: m_history[t] = &m_cmd[(t+1) * (m_cmdMaxLen+1)]
  char*          m_cmd;
  uint16_t       m_cmdIdx;     // position of the next typed character
  uint16_t       m_cmdLen;
  const uint16_t m_cmdMaxLen;

  // Circular buffer. The entry at m_historyHead holds the line being typed
  // while an older command is displayed.
  const uint8_t m_historySize;
  uint8_t       m_historyHead;
  uint8_t       m_historyCount;
  uint8_t       m_historyIdx;  // 0: line being typed, 1: last command...

  // Terminal. Screen positions start at 1.
  uint16_t m_screenW, m_screenH;   // 0: unknown
  int16_t  m_startX, m_startY;     // first character of the command, 0: unknown
  uint16_t m_shownIdx;             // index in the command of the terminal's cursor

  char* historyEntry(uint8_t idx);
  bool  positionKnown() const { return m_screenW && m_startX; }

  void discardInput();
  void startLine();
  void query(Query type);
  void handleChar(char c);
  void handleEnter();
  void handleKey(char final);
  void handlePosition();
  void insertChar(char c);
  void deleteChar();
  void recallHistory(uint8_t idx);
  void printFrom(uint16_t idx);
  void moveTo(uint16_t idx);
  void updateCursor();
};

#endif
