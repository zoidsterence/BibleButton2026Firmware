/*
  Copyright (c) 2016 Arduino LLC. All right reserved.

  This library is free software; you can redistribute it and/or
  modify it under the terms of the GNU Lesser General Public
  License as published by the Free Software Foundation; either
  version 2.1 of the License, or (at your option) any later version.

  This library is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; without even the implied warranty of
  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU
  Lesser General Public License for more details.

  You should have received a copy of the GNU Lesser General Public
  License along with this library; if not, write to the Free Software
  Foundation, Inc., 51 Franklin St, Fifth Floor, Boston, MA 02110-1301 USA
*/

#include <I2S.h>

#include "AudioOutI2S.h"

#ifndef AUDIOOUTI2S_DEBUG_STOP
#define AUDIOOUTI2S_DEBUG_STOP 1
#endif

#ifndef AUDIOOUTI2S_DISABLE_I2S_END
#define AUDIOOUTI2S_DISABLE_I2S_END 1
#endif

#ifndef AUDIOOUTI2S_STOP_SILENCE_BYTES
#define AUDIOOUTI2S_STOP_SILENCE_BYTES 2048
#endif

#ifndef AUDIOOUTI2S_STOP_SILENCE_CHUNK_BYTES
#define AUDIOOUTI2S_STOP_SILENCE_CHUNK_BYTES 256
#endif

#if AUDIOOUTI2S_DEBUG_STOP
#define AUDIOOUTI2S_LOG(message)                \
  do {                                          \
    if (Serial) {                               \
      Serial.print("[AudioOutI2S] ");         \
      Serial.println(message);                  \
    }                                           \
  } while (0)
#else
#define AUDIOOUTI2S_LOG(message) do { } while (0)
#endif

static void writeSilenceBytes(size_t totalBytes)
{
  uint8_t silence[AUDIOOUTI2S_STOP_SILENCE_CHUNK_BYTES];
  memset(silence, 0x00, sizeof(silence));

  while (totalBytes > 0) {
    size_t n = (totalBytes > sizeof(silence)) ? sizeof(silence) : totalBytes;
    I2S.write(silence, n);
    totalBytes -= n;
  }
}

static unsigned long silenceDrainTimeUs(size_t silenceBytes, long sampleRate, int bitsPerSample, int channels)
{
  if (sampleRate <= 0 || bitsPerSample <= 0 || channels <= 0) {
    // Conservative fallback if format metadata is unavailable.
    return 3000;
  }

  const unsigned long long bitsPerFrame = (unsigned long long)bitsPerSample * (unsigned long long)channels;
  if (bitsPerFrame == 0) {
    return 3000;
  }

  const unsigned long long frames = ((unsigned long long)silenceBytes * 8ULL + bitsPerFrame - 1ULL) / bitsPerFrame;
  const unsigned long long dataUs = (frames * 1000000ULL + (unsigned long long)sampleRate - 1ULL) / (unsigned long long)sampleRate;

  // Add margin for I2S FIFO/DMA and scheduling jitter.
  const unsigned long long marginUs = 1500ULL;
  return (unsigned long)(dataUs + marginUs);
}

static void waitMicrosecondsSafe(unsigned long totalUs)
{
  while (totalUs >= 1000UL) {
    delay(1);
    totalUs -= 1000UL;
  }

  if (totalUs > 0) {
    delayMicroseconds((unsigned int)totalUs);
  }
}

AudioOutI2SClass::AudioOutI2SClass() :
  _input(NULL),
  _pendingEndInput(NULL),
  _loop(false),
  _paused(false),
  _inCallback(false),
  _stopRequested(false),
  _i2sActive(false),
  _activeSampleRate(-1),
  _activeBitsPerSample(-1)
{
}

AudioOutI2SClass::~AudioOutI2SClass()
{

}

int AudioOutI2SClass::canPlay(AudioIn& input)
{
  int bitsPerSample = input.bitsPerSample();
  int channels = input.channels();

  if (bitsPerSample != 8 && bitsPerSample != 16 && bitsPerSample != 32) {
    return 0;
  }

  if (channels != 1 && channels != 2) {
    return 0;
  }

  return 1;
}

int AudioOutI2SClass::play(AudioIn& input)
{
  return startPlayback(input, false);
}

int AudioOutI2SClass::loop(AudioIn& input)
{
  return startPlayback(input, true);
}

int AudioOutI2SClass::pause()
{
  if (!isPlaying()) {
    return 0;
  }

  _paused = true;

  return 1;
}

int AudioOutI2SClass::resume()
{
  if (!_paused) {
    return 0;
  }

  _paused = false;

  // play some silence to get things going
  uint8_t silence[512];
  memset(silence, 0x00, sizeof(silence));

  I2S.write(silence, sizeof(silence));
  I2S.write(silence, sizeof(silence));

  return 1;
}

int AudioOutI2SClass::stop()
{
  bool inCallback;

  AUDIOOUTI2S_LOG("stop: enter");

  if (!_i2sActive && !_input && !_pendingEndInput) {
    AUDIOOUTI2S_LOG("stop: nothing active");
    return 0;    
  }

  noInterrupts();
  inCallback = _inCallback;

  if (inCallback) {
    // Defer teardown from callback context; some cores can deadlock in I2S.end().
    _pendingEndInput = _input;
    _input = NULL;
    _paused = false;
    _stopRequested = true;

    interrupts();

    AUDIOOUTI2S_LOG("stop: deferred from callback");

    return 1;
  }

  _stopRequested = true;
  interrupts();

  AUDIOOUTI2S_LOG("stop: finalize now");

  return finalizeStop(false);
}

void AudioOutI2SClass::wake()
{
  // After deep sleep, software state can be stale relative to I2S hardware.
  // Force a clean re-begin path on next playback.
  AUDIOOUTI2S_LOG("wake: force backend reinit on next play");

  _i2sActive = false;
  _activeSampleRate = -1;
  _activeBitsPerSample = -1;
}

void AudioOutI2SClass::preSleep()
{
  AUDIOOUTI2S_LOG("preSleep: forcing I2S end");

  // Called from application code before entering deep sleep.
  // This path intentionally forces I2S.end() even when normal runtime stops skip it.
  _stopRequested = true;
  finalizeStop(true);
}

int AudioOutI2SClass::finalizeStop(bool forceI2SEnd)
{
  AudioIn* input;
  bool i2sActive;
  int channels;
  unsigned long drainUs;

  AUDIOOUTI2S_LOG("finalizeStop: begin");

  noInterrupts();

  input = _pendingEndInput ? _pendingEndInput : _input;
  i2sActive = _i2sActive;

  _pendingEndInput = NULL;
  _input = NULL;
  _loop = false;
  _paused = false;
  _stopRequested = true;

  interrupts();

  channels = input ? input->channels() : 2;
  drainUs = silenceDrainTimeUs(
    AUDIOOUTI2S_STOP_SILENCE_BYTES,
    _activeSampleRate,
    _activeBitsPerSample,
    channels
  );

  if (input) {
    AUDIOOUTI2S_LOG("finalizeStop: before endInput");
    endInput(input);
    AUDIOOUTI2S_LOG("finalizeStop: after endInput");
  }

  if (i2sActive) {
    // Keep callback active, push silence, then wait for drain before teardown.
    AUDIOOUTI2S_LOG("finalizeStop: write silence");
    writeSilenceBytes(AUDIOOUTI2S_STOP_SILENCE_BYTES);

    AUDIOOUTI2S_LOG("finalizeStop: wait for silence drain");
    waitMicrosecondsSafe(drainUs);

    AUDIOOUTI2S_LOG("finalizeStop: detach callback");
    I2S.onTransmit(NULL);

  #if AUDIOOUTI2S_DISABLE_I2S_END
    if (forceI2SEnd) {
      AUDIOOUTI2S_LOG("finalizeStop: force I2S.end");
      I2S.end();
      _i2sActive = false;
      _activeSampleRate = -1;
      _activeBitsPerSample = -1;
    } else {
      AUDIOOUTI2S_LOG("finalizeStop: skip I2S.end");
    }
  #else
    AUDIOOUTI2S_LOG("finalizeStop: before I2S.end");
    I2S.end();
    AUDIOOUTI2S_LOG("finalizeStop: after I2S.end");
    _i2sActive = false;
    _activeSampleRate = -1;
    _activeBitsPerSample = -1;
  #endif
  }

  _stopRequested = false;

  AUDIOOUTI2S_LOG("finalizeStop: done");

  return 1;
}

int AudioOutI2SClass::isPlaying()
{
  if (_stopRequested && !_inCallback) {
    finalizeStop(false);
  }

  return !_paused && (_input != NULL);
}

int AudioOutI2SClass::isPaused()
{
  return _paused;
}

int AudioOutI2SClass::startPlayback(AudioIn& input, bool loop)
{
  long sampleRate = input.sampleRate();
  int bitsPerSample = input.bitsPerSample();

  if (_i2sActive || _input || _pendingEndInput || _stopRequested) {
    stop();
  }

  I2S.onTransmit(AudioOutI2SClass::onI2STransmit);

  if (_i2sActive) {
    if (_activeSampleRate != sampleRate || _activeBitsPerSample != bitsPerSample) {
      AUDIOOUTI2S_LOG("startPlayback: active I2S format mismatch");
      AUDIOOUTI2S_LOG("startPlayback: enable I2S.end or use matching format");
      I2S.onTransmit(NULL);
      return 0;
    }
  } else {
    if (!I2S.begin(I2S_PHILIPS_MODE, sampleRate, bitsPerSample)) {
      AUDIOOUTI2S_LOG("startPlayback: I2S.begin failed, trying recovery end+begin");

      I2S.onTransmit(NULL);
#if AUDIOOUTI2S_DISABLE_I2S_END
      I2S.end();
      if (!I2S.begin(I2S_PHILIPS_MODE, sampleRate, bitsPerSample)) {
        AUDIOOUTI2S_LOG("startPlayback: recovery begin failed");
        return 0;
      }
#else
      return 0;
#endif
    }

    _i2sActive = true;
    _activeSampleRate = sampleRate;
    _activeBitsPerSample = bitsPerSample;
  }

  if (!beginInput(&input)) {
    I2S.onTransmit(NULL);
#if !AUDIOOUTI2S_DISABLE_I2S_END
    I2S.end();
    _i2sActive = false;
    _activeSampleRate = -1;
    _activeBitsPerSample = -1;
#endif
    return 0;
  }

  _input = &input;
  _pendingEndInput = NULL;
  _loop = loop;
  _paused = false;
  _stopRequested = false;

  uint8_t silence[512];
  memset(silence, 0x00, sizeof(silence));

  I2S.write(silence, sizeof(silence));
  I2S.write(silence, sizeof(silence));

  return 1;
}

void AudioOutI2SClass::onTransmit()
{
  _inCallback = true;

  if (_stopRequested || !_input) {
    // Keep the data line quiet while stop teardown is pending outside callback context.
    writeSilenceBytes(AUDIOOUTI2S_STOP_SILENCE_CHUNK_BYTES);
    _inCallback = false;
    return;
  }

  if (_paused) {
    _inCallback = false;
    return;
  }

  int channels = _input->channels();

  uint8_t data[512];
  size_t length = sizeof(data);

  if (channels == 1) {
    length /= 2;
  }

  int n = readInput(_input, data, length);

  if (n == 0) {
    if (!_loop) {
      // non-looped playback, we are done
      stop();
      _inCallback = false;
      return;
    }

    // reset the input
    if (!resetInput(_input)) {
      stop();
      _inCallback = false;
      return;
    }

    // read the input (again)
    n = readInput(_input, data, length);
  }

  if (channels == 1) {
    monoToStereo(data, n, _input->bitsPerSample());

    n *= 2;
  }

  I2S.write(data, n);

  _inCallback = false;
}

void AudioOutI2SClass::onI2STransmit()
{
  AudioOutI2S.onTransmit();
}

AudioOutI2SClass AudioOutI2S;
