#ifndef LD2450_H
#define LD2450_H

#include <Arduino.h>

// LD2450 Configuration Commands
#define CMD_ENABLE_CONFIG    0xFF, 0x00, 0x01, 0x00
#define CMD_DISABLE_CONFIG   0xFE, 0x00
#define CMD_READ_VERSION     0xA0, 0x00
#define CMD_RESTART          0xA3, 0x00

// Frame structure constants
#define FRAME_HEADER_SIZE    4
#define FRAME_TAIL_SIZE      4
#define MIN_FRAME_SIZE       23

class LD2450 {
public:
  LD2450(HardwareSerial* serial);
  void begin();
  void enableConfig();
  void disableConfig();
  void restart();
  bool readTargets();
  
private:
  HardwareSerial* _serial;
  void sendCommand(const uint8_t* cmd, size_t len);
  bool validateFrame(uint8_t* data, size_t len);
};

#endif