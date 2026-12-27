#include "blum_servo_drive.h"
#include <Preferences.h>

#ifdef BLUM_DEBUG
 #define Serialprint(...) Serial.print(__VA_ARGS__)
 #define Serialprintln(...) Serial.println(__VA_ARGS__)
 #define Serialprintf(...) Serial.printf(__VA_ARGS__)
#else
 #define Serialprint(...)
 #define Serialprintln(...)
 #define Serialprintf(...)
#endif

#define SYNC_WAIT_TIMEOUT 20000

BlumServoDrive::BlumServoDrive(RF24* radio, uint32_t id) {
  _radio = radio;
  _id = id;
  _devID = 0x94;
  _event_callback = nullptr;
  _currentPeerID = 0;
  _requested_open = false;
  _retries = 0;
  _sequence = 1;
  _state = BLUM_ACTIVE;
  _last_state_transition = 0;
  _loophandle = nullptr;
  // created here, not in begin(): the sketch may call getters even if begin() is never called
  _mutex = xSemaphoreCreateRecursiveMutex();
}

void BlumServoDrive::lock() {
  xSemaphoreTakeRecursive(_mutex, portMAX_DELAY);
}

void BlumServoDrive::unlock() {
  xSemaphoreGiveRecursive(_mutex);
}

// call with the mutex held
void BlumServoDrive::queueEvent(event_t event, uint32_t peerID) {
  _pending_events.push_back(std::make_pair(event, peerID));
}

// call without holding the mutex
void BlumServoDrive::dispatchEvents() {
  while(true) {
    lock();
    if(_pending_events.empty()) {
      unlock();
      return;
    }
    std::pair<event_t, uint32_t> ev = _pending_events.front();
    _pending_events.erase(_pending_events.begin());
    int idx = findPeerIdx(ev.second);
    unlock();
    if(ev.first == UNLINK) {
      if(idx < 0) {
        continue; // already removed
      }
      // the callback may still read the peer by index, so it is erased afterwards
      if(_event_callback) {
        _event_callback(UNLINK, idx);
      }
      lock();
      auto it = std::find_if(_peers.begin(), _peers.end(), [&ev] (const Peer* p) { return p->getID() == ev.second; });
      if(it != _peers.end()) {
        Peer* p = *it;
        _peers.erase(it);
        delete p;
        storeConfig();
      }
      unlock();
    } else if(_event_callback) {
      _event_callback(ev.first, idx);
    }
  }
}

bool BlumServoDrive::begin(uint8_t level) {
  lock();
  _radio->setPALevel(level);  // RF24_PA_MAX is default.
  _radio->setDataRate(RF24_1MBPS);
  _radio->enableDynamicPayloads();
  _radio->disableCRC();
  _radio->enableAckPayload();
  _radio->stopListening();
  _radio->setChannel(4);
  //_radio->openReadingPipe(0, addressFromID(_id, 0));
  _radio->closeReadingPipe(0);
  _radio->openReadingPipe(1, addressFromID(_id, 1));
  _radio->openReadingPipe(2, 0x02);
  _radio->startListening();

  loadConfig();

  _sequence = 1;
  _state = BLUM_ACTIVE;
  _last_state_transition = millis();
  unlock();
  // event callbacks run in this task (e.g. Homie publishConfig), so leave some stack headroom
  xTaskCreatePinnedToCore(this->radioLoopTask, "BlumLoop", 6144, (void*)this, 5, &_loophandle, ARDUINO_RUNNING_CORE);

  return true;
}

//function to convert ascii char[] to hex-string (char[])
void BlumServoDrive::payloadToHex(unsigned char* input, char* output, uint8_t inputSize ) {
  int loop=0;
  int i=0;
  while (loop < inputSize) {
    sprintf((char*)(output + i), "%02X ", input[loop]);
    loop += 1;
    i += 3;
  }
}

void BlumServoDrive::printPayload(Payload &payload) {
  char str[payload.len*3+2];
  str[0] = ' ';
  str[payload.len*3] = '\0';
  payloadToHex(payload.data, &str[1], payload.len);
  Serialprintln(str);
}

uint64_t BlumServoDrive::addressFromID(uint32_t id, unsigned char idx) {
  // 0xDD LL NN MM 0X
  return 0xdd00000000LL | ((uint64_t)(id & 0xFF)<<24)
                        | ((uint64_t)((id >> 8) & 0xFF)<<16)
                        | ((uint64_t)((id >> 16) & 0xFF)<<8)
                        | (uint64_t)idx;
}

bool BlumServoDrive::preparePayload(PayloadTypes type, Payload* payload, uint32_t peerID) {
  switch(type) {
    case BLUM_C4_ACK:
      payload->len = sizeof(ch4_ack);
      memcpy(payload->data, ch4_ack, payload->len);
      break;
    case BLUM_C4_SYNC_ACK:
      payload->len = sizeof(ch4_sync_ack);
      memcpy(payload->data, ch4_sync_ack, payload->len);
      payload->data[13] = _devID;
      break;
    case BLUM_C4_ACT_REQ:
      payload->len = sizeof(ch4_activation_cmd);
      memcpy(payload->data, ch4_activation_cmd, payload->len);
      break;
    case BLUM_C4_POS_REQ:
      payload->len = sizeof(ch4_position_cmd);
      memcpy(payload->data, ch4_position_cmd, payload->len);
      break;
    case BLUM_C4_SYNC_BUTTON:
      payload->len = sizeof(ch4_sync_button_cmd);
      memcpy(payload->data, ch4_sync_button_cmd, payload->len);
      payload->data[12] = _devID;
      break;
    case BLUM_C10_DISCOVER:
      payload->len = sizeof(ch10_discover);
      memcpy(payload->data, ch10_discover, payload->len);
      break;
    case BLUM_C10_DISCOVER_ACK:
      payload->len = sizeof(ch10_discover_ack);
      memcpy(payload->data, ch10_discover_ack, payload->len);
      break;
    case BLUM_C4_RESET:
      payload->len = sizeof(ch4_reset);
      memcpy(payload->data, ch4_reset, payload->len);
      break;
    case BLUM_C4_POWERON:
      payload->len = sizeof(ch4_power_on);
      memcpy(payload->data, ch4_power_on, payload->len);
      break;
    default:
      Serialprintf(F("payload type %d not handled\r\n"), type);
      return false;
  }
  payload->data[0] = (_id >> 16) & 0xFF;
  payload->data[1] = (_id >> 8) & 0xFF;
  payload->data[2] = _id & 0xFF;
  if(type == BLUM_C4_POWERON) {
    return true;
  }
  payload->data[7] = _sequence++;
  if(payload->len > 12) {
    payload->data[9] = (peerID >> 16) & 0XFF;
    payload->data[10] = (peerID >> 8) & 0XFF;
    payload->data[11] = peerID & 0xFF;
  }
  return true;
}

bool BlumServoDrive::sendPacket(Payload &sendPayload, Payload &ackPayload, uint64_t address) {
  ackPayload.len = 0;
  printPayload(sendPayload);
  Serialprintf(F("send : %10llX(%d)\r\n"), address, millis());
  _radio->stopListening();
  _radio->openWritingPipe(address);
  bool success = _radio->write(sendPayload.data, sendPayload.len);      // transmit 
  if(success) {
    Serialprint("got send ack");
    delay(1);
    ackPayload.len = _radio->getDynamicPayloadSize(); // see if there was a ack payload
    if(ackPayload.len) {
       _radio->read(ackPayload.data, ackPayload.len);
       Serialprint(" with ack payload");
       printPayload(ackPayload);
    } else {
      Serialprintln(" without payload");
    }
  } else {
    Serialprintln("no ack");
  }
  _radio->startListening();
  return success;
}

bool BlumServoDrive::sendPacket(PayloadTypes type, Payload &ackPayload, uint32_t peerID, uint8_t pipe) {
  Payload payload;
  uint64_t address;
  preparePayload(type, &payload, peerID);
  if(type == BLUM_C10_DISCOVER) {
    Serialprintf(F("send payload to sync_cfg"));
    address = sync_cfg_addr;
  } else {
    Serialprintf(F("send payload to %06X.%d"), peerID, pipe);
    address = addressFromID(peerID, pipe);
  }
  return sendPacket(payload, ackPayload, address);
}

void BlumServoDrive::setAutoAckPayload(PayloadTypes type, uint32_t peerID, uint8_t pipe) {
  Payload autoAckPayload;
  preparePayload(type, &autoAckPayload, peerID);
  Serialprintf("set autoack payload on %d:", pipe);
  printPayload(autoAckPayload);
  _radio->stopListening();
  _radio->writeAckPayload(pipe, autoAckPayload.data, autoAckPayload.len);
  _radio->startListening();
}

bool BlumServoDrive::loadConfig() {
  Preferences prefs;
  lock();
  if(prefs.begin("config")) {
    size_t len = prefs.getBytesLength("PeerIDs");
    size_t states_len = prefs.getBytesLength("PeerStates");
    std::vector<uint8_t> peer_states(states_len);
    if(states_len > 0) {
      prefs.getBytes("PeerStates", peer_states.data(), states_len);
    }
    if(len > 0) {
      // buffer rounded up: getBytes needs room for all len bytes, even if len is no multiple of 4
      std::vector<uint32_t> peer_ids((len + 3) / 4);
      prefs.getBytes("PeerIDs", peer_ids.data(), len);
      for(int i = 0; i < len/4; ++i) {
        Peer* peer = new Peer(peer_ids[i]);
        char n[16];
        sprintf(n, "name_%04X", peer_ids[i]);
        String name = prefs.getString(n);
        if(!name.isEmpty()) {
          peer->setName(name);
        }
        if(i < states_len) {
          peer->setState(peer_states[i]);
        }
        _peers.push_back(peer);
      }
    }
    prefs.end();
  } else {
    unlock();
    return false;
  }
  unlock();
  return true;
}

bool BlumServoDrive::storeConfig() {
  Preferences prefs;
  lock();
  size_t len = _peers.size();
  if(!prefs.begin("config")) {
    unlock();
    return false;
  }
  prefs.clear();
  std::vector<uint32_t> peer_ids(len);
  std::vector<uint8_t> peer_states(len);
  for(int i = 0; i < len; ++i) {
    peer_ids[i] = _peers.at(i)->getID();
    peer_states[i] = _peers.at(i)->getState();
  }
  bool ok = true;
  if(len) { // putBytes() returns 0 for length 0
    ok = (prefs.putBytes("PeerIDs", peer_ids.data(), len*4) == len*4) &&
         (prefs.putBytes("PeerStates", peer_states.data(), len) == len);
  }
  for(int i = 0; ok && (i < len); ++i) {
    char n[16];
    snprintf(n, sizeof(n), "name_%04X", peer_ids[i]);
    String name = _peers.at(i)->getName();
    if(!name.isEmpty()) {
      ok = prefs.putString(n, name);
    }
  }
  if(!ok) {
    prefs.clear();
  }
  prefs.end();
  unlock();
  return ok;
}

int BlumServoDrive::getPeerCount(){
  lock();
  int count = _peers.size();
  unlock();
  return count;
}

uint32_t BlumServoDrive::getPeerID(uint idx) {
  uint32_t id = 0;
  lock();
  if(idx < _peers.size()) {
    id = _peers.at(idx)->getID();
  }
  unlock();
  return id;
}

void BlumServoDrive::setPeerName(uint idx, String name) {
  lock();
  if(idx < _peers.size()) {
    _peers.at(idx)->setName(name);
  }
  unlock();
}

String BlumServoDrive::getPeerName(uint idx) {
  String name("out of range");
  lock();
  if(idx < _peers.size()) {
    name = _peers.at(idx)->getName();
  }
  unlock();
  return name;
}

bool BlumServoDrive::removePeerIdx(uint idx) {
  lock();
  if(idx >= _peers.size()) {
    unlock();
    return false;
  }
  uint32_t peerID = _peers.at(idx)->getID();
  Payload ackPayload;
  Serialprintf(F("send reset to %06X.2"), peerID);
  sendPacket(BLUM_C4_RESET, ackPayload, peerID, 2);
  removePeer(peerID);
  unlock();
  dispatchEvents();
  return true;
}

bool BlumServoDrive::sendSyncIdentify(uint idx) {
  lock();
  if(idx >= _peers.size()) {
    unlock();
    return false;
  }
  uint32_t peerID = _peers.at(idx)->getID();
  Payload ackPayload;
  Serialprintf(F("send sync identify to %06X.2"), peerID);
  bool success = sendPacket(BLUM_C4_SYNC_BUTTON, ackPayload, peerID, 2);
  unlock();
  return success;
}

uint8_t BlumServoDrive::getPeerState(uint idx) {
  uint8_t state = 0;
  lock();
  if(idx < _peers.size()) {
    state = _peers.at(idx)->getState();
  }
  unlock();
  return state;
}

bool BlumServoDrive::sendMovePos() {
  Payload ackPayload, sendPayload;
  preparePayload(BLUM_C4_POS_REQ, &sendPayload, _currentPeerID);
  Serialprintf("open: %d\r\n", _requested_open);
  if(_requested_open) {
    sendPayload.data[12] = 0x10;
  }
  bool success = sendPacket(sendPayload, ackPayload, addressFromID(_currentPeerID, 2));
  if(success) {
    Peer* peer = findPeer(_currentPeerID);
    if(peer) { // may have been removed meanwhile
      peer->setState(sendPayload.data[12]);
    }
  }
  return success;
}


bool BlumServoDrive::sendMove(uint idx, bool open) {
  lock();
  if(idx >= _peers.size()) {
    unlock();
    return false;
  }
  if((_state >= BLUM_SYNC) && (_state <= BLUM_SYNC_WAIT_REC_ACK)) {
    // a move ends a running pairing; the pairing may have left the radio on channel 10
    Serialprintln(F("move requested, pairing aborted"));
    setNormalMode();
    queueEvent(SYNC_END, 0); // no peer
  }
  _currentPeerID = _peers.at(idx)->getID();
  _requested_open = open;
  _retries = 5;
  _state = BLUM_MOVE;
  _last_state_transition = millis();
  unlock();
  return true;
}

bool BlumServoDrive::toggleState(uint idx) {
  lock();
  if(idx >= _peers.size()) {
    unlock();
    return false;
  }
  bool result = true;
  uint8_t state = _peers.at(idx)->getState();
  if(state == 0x01) {
    result = sendMove(idx, true);
  } else if(state == 0x10) {
    result = sendMove(idx, false);
  }
  unlock();
  return result;
}

// back to channel 4 with the normal pipes; call with the mutex held
void BlumServoDrive::setNormalMode() {
  _radio->stopListening();
  _radio->flush_tx();
  _radio->flush_rx();
  _radio->setChannel(4);
  _radio->closeReadingPipe(0);
  _radio->openReadingPipe(1, addressFromID(_id, 1));
  _radio->openReadingPipe(2, 0x02);
  _radio->startListening();
}

bool BlumServoDrive::startSync() {
  lock();
  _radio->stopListening();
  _radio->flush_rx();
  _radio->flush_tx();
  _radio->setChannel(10);
  _radio->openReadingPipe(0, sync_cfg_addr);
  _state = BLUM_SYNC;
  _retries = 5;
  setAutoAckPayload(BLUM_C10_DISCOVER_ACK, 0, 0);
  _last_state_transition = millis();
  unlock();
  return true;
}

void BlumServoDrive::setCallback(void (*callback)(event_t event, int peer_idx)) {
  _event_callback = callback;
}

void BlumServoDrive::handleDiscover(Payload &recPayload) {
  Serialprintln(F("sync data"));
  _currentPeerID = (uint32_t)recPayload.data[0]<<16 | (uint32_t)recPayload.data[1]<<8 | recPayload.data[2];
  _radio->stopListening();
  _radio->flush_tx();
  _radio->flush_rx();
  _radio->setChannel(4);
  _radio->closeReadingPipe(0);
  _radio->startListening();
}

bool BlumServoDrive::sendSynAck() {
  if(!_currentPeerID) {
    Serialprintln(F("no peer, not sending syn ack"));
    return false;
  }
  Payload ackPayload;
  Serialprintln(F("send syn ack packet"));
  bool success = sendPacket(BLUM_C4_SYNC_ACK, ackPayload, _currentPeerID, 2);
  if(!success) {
    return false;
  }
  if(success && (ackPayload.len > 5) && (ackPayload.data[0] != ackPayload.data[1])) {
    //_sent_sync_ack = true;
    return true;
  }
  if(success) {
    return sendPacket(BLUM_C4_SYNC_BUTTON, ackPayload,  _currentPeerID, 2);
  }
  return false;
}

void BlumServoDrive::handleSynAck(Payload &recPayload) {
  Serialprintln(F("sync_ack data"));
  if(recPayload.len) {
    uint32_t peerID = (uint32_t)recPayload.data[0]<<16 | (uint32_t)recPayload.data[1]<<8 | recPayload.data[2];
    _currentPeerID = peerID;
    if(recPayload.data[5] == 0x03) { // seems to be syn ack
      addPeer(peerID);
    }
  }
}

int BlumServoDrive::findPeerIdx(uint32_t peerID) {
  int idx = -1;
  lock();
  auto p = std::find_if(_peers.begin(), _peers.end(), [&peerID] (const Peer* p) { return p->getID() == peerID; });
  if(p != _peers.end()) {
    idx = std::distance(_peers.begin(), p);
  }
  unlock();
  return idx;
}

// call with the mutex held; the pointer is only valid while it is held
Peer* BlumServoDrive::findPeer(uint32_t peerID) {
  int idx = findPeerIdx(peerID);
  if(idx < 0) {
    return nullptr;
  }
  return _peers.at(idx);
}

void BlumServoDrive::addPeer(uint32_t peerID) {
  if(findPeer(peerID)) {
    Serialprintln(F("Peer already paired"));
  } else {
    Serialprint(F("new Peer "));
    Serialprintln(peerID, HEX);
    Peer* p = new Peer(peerID);
    _peers.push_back(p);
    storeConfig();
    queueEvent(NEWPEER, peerID);
  }
}

// the peer is erased (and freed) in dispatchEvents() after the UNLINK callback
void BlumServoDrive::removePeer(uint32_t peerID) {
  if(findPeer(peerID)) {
    queueEvent(UNLINK, peerID);
  } else {
    Serialprintln(F("Peer not found"));
  }
}

void BlumServoDrive::radioLoop() {
  //unsigned char payload[32];
  bool got_packet = false;
  uint8_t pipe;
  Payload recPayload;
  if(_radio->available(&pipe)) { // is there a payload? get the pipe number that recieved it
    got_packet = true;
    recPayload.len = _radio->getDynamicPayloadSize(); // get the size of the payload
    _radio->read(recPayload.data, recPayload.len);    // fetch payload from FIFO
    Serialprintf(F("received on .%d (%lu) "), pipe, millis());
    printPayload(recPayload);
    if(recPayload.len < 6) { // all handlers read peer ID (bytes 0-2) and command (byte 5)
      Serialprintln(F("packet too short, ignored"));
      got_packet = false;
    }
  }
  Payload ack_payload;
  static uint32_t last_send = 0;
  uint32_t ti = millis();
  switch(_state) {
    case BLUM_SYNC:
      if((ti - last_send) > SEND_INTERVAL) {
        last_send = ti;
        Serialprintln(F("Sending discover"));
        if(sendPacket(BLUM_C10_DISCOVER, ack_payload, 0)) {
          Serialprint(F("got ack "));
          if(ack_payload.len) {
            Serialprintln(F("with payload"));
            if((ack_payload.len > 11) && (ack_payload.data[5] == 0x82)) {
              Serialprintln(F(" 82 in payload, adding peer"));
              uint32_t peerID = (uint32_t)ack_payload.data[0]<<16 | (uint32_t)ack_payload.data[1]<<8 | ack_payload.data[2];
              addPeer(peerID);
              // the sync ack goes to this peer on channel 4, as after a received discover
              setNormalMode();
              _currentPeerID = peerID;
              _retries = 5;
              _state = BLUM_SYNC_SEND_ACK;
              _last_state_transition = ti;
            } else {
              Serialprintln(F("no 82 in payload, listen"));
              _radio->stopListening();
              _radio->setChannel(4);
              _radio->closeReadingPipe(0);
              _radio->openReadingPipe(1, addressFromID(_id, 1));
              _radio->openReadingPipe(2, 0x02);
              setAutoAckPayload(BLUM_C4_SYNC_ACK, _currentPeerID, 2);
              _state = BLUM_SYNC_WAIT_REC_ACK;
              _last_state_transition = ti;
            }
          } else {
            Serialprintln(F("with empty payload, retry"));
          }
        } else {
          if(!_retries) {
            Serialprintln(F("got no ack, wait for discover on ch10"));
            setAutoAckPayload(BLUM_C10_DISCOVER_ACK, 0, 0);
            _state = BLUM_SYNC_WAIT_DISCOVER;
            _last_state_transition = millis();
          }
          _retries--;
        }
      }
      //break;
    case BLUM_SYNC_WAIT_DISCOVER:
      if(got_packet && (pipe == 0)) {
        handleDiscover(recPayload);
        got_packet = false;
        _state = BLUM_SYNC_SEND_ACK;
//        _state = BLUM_SYNC_WAIT_REC_ACK;
        _retries = 5;
        last_send = ti;
        _last_state_transition = millis();
      }
      break;
    case BLUM_SYNC_WAIT_REC_ACK:
      if(got_packet) {
        Serialprint("got SYN Ack: ");
        printPayload(recPayload);
        handleSynAck(recPayload);
        queueEvent(SYNC_END, _currentPeerID);
        got_packet = false;
        _state = BLUM_ACTIVE;
        _last_state_transition = ti;
      }
      break;
    case BLUM_SYNC_SEND_ACK:
      if((ti - last_send) > SEND_INTERVAL) {
        last_send = ti;
        if(_retries) {
          _retries--;
          if(sendSynAck()) {
            Serialprintln("sync ack ok");
            queueEvent(SYNC_END, _currentPeerID);
            _state = BLUM_ACTIVE;
          }
        } else {
          Serialprintln("sync ack retries exceeded");
            queueEvent(SYNC_END, 0); // no peer
          _state = BLUM_ACTIVE;
        }
      }
      break;
    case BLUM_MOVE_WAIT_ACK:
      if((ti - last_send) > SEND_INTERVAL) {
        last_send = ti;
        if(_retries) {
          _retries--;
          if(sendMovePos()) {
            Serialprintln("move pos ack ok");
            _state = BLUM_ACTIVE;
            queueEvent(_requested_open ? OPEN : CLOSE, _currentPeerID);
          }
        } else {
          Serialprintln("move retries exceeded");
          _state = BLUM_ACTIVE;
        }
      }
      break;
    case BLUM_MOVE:
      if((ti - last_send) > SEND_INTERVAL) {
        last_send = ti;
        if(_retries) {
          _retries--;
          if(sendPacket(BLUM_C4_ACT_REQ, ack_payload, _currentPeerID, 2)) {
            Serialprintln("move wake ack ok");
            _retries = 5;
            last_send -= SEND_INTERVAL;
            _state = BLUM_MOVE_WAIT_ACK;
          }
        } else {
          Serialprintln("move retries exceeded");
          _state = BLUM_ACTIVE;
        }
      }
      break;
    case BLUM_ACTIVE:
      if(got_packet) {
        if(recPayload.data[5] == 0xA5) {
          Serialprintln("got A5 ack");
          got_packet = false;
          break;
        }
        uint32_t peerID = (uint32_t)recPayload.data[0]<<16 | (uint32_t)recPayload.data[1]<<8 | recPayload.data[2];
        addPeer(peerID);
        Payload ackPayload;
        Serialprintln(F("send c4 ack"));
        bool success = sendPacket(BLUM_C4_ACK, ackPayload, peerID, 2);
        if (success && (recPayload.data[5] == 0x25)) { // Sync Move Wakeup 
          Serialprintln(F("Sync Move wake received. "));
          got_packet = false;
        } else if ((recPayload.data[5] == 0x26) && (recPayload.len >= 13)) { // state is in byte 12
          Serialprint(F("Sync Move requested from: "));
          Serialprintln(peerID, HEX);
          Serialprint(F(" to: "));
          Serialprintln(recPayload.data[12], HEX);
          Peer* peer = findPeer(peerID);
          if(peer) {
            peer->setState(recPayload.data[12]);
          }
          queueEvent(recPayload.data[12] == 01 ? OPEN : CLOSE, peerID);
          got_packet = false;
        } else if (recPayload.data[5] == 0x27) {
          Serialprint(F("Sync Status requested from."));
          Serialprintln(peerID, HEX);
          addPeer(peerID);
          queueEvent(SYNC_IDENTIFY, peerID);
          got_packet = false;
        } else if (recPayload.data[5] == 0x42) {
          Serialprint("erasing peer");
          Serialprintln(peerID, HEX);
          removePeer(peerID);
          got_packet = false;
        }
      }
      break;
    default:
        Serialprintf("!!! unhandled state %d\r\n", _state);
      break;
  }
  if(got_packet) {
    Serialprint("unhandled packet: ");
    printPayload(recPayload);
  }

  if((_state != BLUM_ACTIVE) && ((millis() - _last_state_transition) > SYNC_WAIT_TIMEOUT)) {
    Serialprintln("Sync timeout");
    setNormalMode();
    _state = BLUM_ACTIVE;
    _last_state_transition = millis();
    queueEvent(SYNC_END, 0); // no peer
  }

  static int last_state = 0;
  if(_state != last_state) {
    Serialprintf("state change %d -> %d ch:%d\r\n", last_state, _state, _radio->getChannel());
    _last_state_transition = millis();
    last_state = _state;
  }
}

void BlumServoDrive::radioLoopTask(void * parameters) {
  BlumServoDrive* p = static_cast<BlumServoDrive*>(parameters);
  while(1) {
    p->lock();
    p->radioLoop();
    p->unlock();
    p->dispatchEvents(); // callbacks outside the lock
    vTaskDelay(10 / portTICK_PERIOD_MS);
  }
}