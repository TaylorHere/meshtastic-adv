#pragma once
#include "PowerFSM.h"
#include "concurrency/OSThread.h"
#include "configuration.h"
#include "main.h"
#include "sleep.h"
#include <math.h>
#include <memory>

#ifdef HAS_I2S
#include <AudioFileSourcePROGMEM.h>
#include <AudioGeneratorRTTTL.h>
#include <AudioOutputI2S.h>
#include <ESP8266SAM.h>

#ifdef USE_XL9555
#include "ExtensionIOXL9555.hpp"
extern ExtensionIOXL9555 io;
#endif

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define AUDIO_THREAD_INTERVAL_MS 100

// advui owns this header (copied over stock by sync-overlay.sh).
//
// Sound design mirrors CommPuter (marceld23): sine PCM at G6=1568 / C7=2093,
// silent lead-in/tail, loudness in the samples. UI clicks are queued entirely
// into I2S DMA before return so SPI redraw cannot underrun mid-tone.
class AudioThread : public concurrency::OSThread
{
  public:
    // CommPuter signature pitches (Hz).
    static constexpr float kG6 = 1568.f;
    static constexpr float kC7 = 2093.f;

    struct Seg {
        float hz;    // 0 = silence
        uint16_t ms;
    };

    AudioThread() : OSThread("Audio") { initOutput(); }

    void beginRttl(const void *data, uint32_t len)
    {
#ifdef T_LORA_PAGER
        io.digitalWrite(EXPANDS_AMP_EN, HIGH);
#endif
        setCPUFast(true);
        beepUntilMs = 0;
        i2sRtttl.reset();
        rtttlFile.reset();
        rtttlFile = std::unique_ptr<AudioFileSourcePROGMEM>(new AudioFileSourcePROGMEM(data, len));
        i2sRtttl = std::unique_ptr<AudioGeneratorRTTTL>(new AudioGeneratorRTTTL());
        if (i2sRtttl->begin(rtttlFile.get(), audioOut.get()))
            i2sStarted = true;
    }

    // CommPuter-style multi-segment sine phrase. ampScale 1.0 ≈ their start chime
    // peak before our SetGain; use ~0.35 for quieter alerts like their msg beep.
    void beginSinePhrase(const Seg *segs, int n, float ampScale = 1.0f)
    {
#ifdef T_LORA_PAGER
        io.digitalWrite(EXPANDS_AMP_EN, HIGH);
#endif
        setCPUFast(true);
        i2sRtttl.reset();
        rtttlFile.reset();
        ensureI2s();
        if (!audioOut || !segs || n <= 0)
            return;

        float amp = 28000.0f * ampScale;
        if (amp > 30000.0f)
            amp = 30000.0f;
        if (amp < 0.f)
            amp = 0.f;

        uint32_t totalMs = 0;
        // Short settle lead (CommPuter uses 40–60 ms for long alerts; UI stays snappier).
        const uint16_t leadMs = 10;
        const uint16_t tailMs = 12;
        totalMs += leadMs;
        for (int i = 0; i < n; i++)
            totalMs += segs[i].ms;
        totalMs += tailMs;

        queueSilence(msToSamples(leadMs));
        for (int i = 0; i < n; i++) {
            if (segs[i].hz <= 0.f || segs[i].ms == 0)
                queueSilence(msToSamples(segs[i].ms));
            else
                queueSine(segs[i].hz, msToSamples(segs[i].ms), amp);
        }
        queueSilence(msToSamples(tailMs));

        beepUntilMs = millis() + totalMs + 8u;
        i2sStarted = true;
    }

    bool isPlaying()
    {
        if (beepUntilMs && (int32_t)(millis() - beepUntilMs) < 0)
            return true;
        beepUntilMs = 0;
        if (i2sRtttl != nullptr)
            return i2sRtttl->isRunning();
        return false;
    }

    void stop()
    {
        beepUntilMs = 0;
        i2sRtttl.reset();
        rtttlFile.reset();
    }

    void setGain(float g)
    {
        if (audioOut)
            audioOut->SetGain(g);
    }

    void readAloud(const char *text)
    {
        beepUntilMs = 0;
        i2sRtttl.reset();
        rtttlFile.reset();

#ifdef T_LORA_PAGER
        io.digitalWrite(EXPANDS_AMP_EN, HIGH);
#endif
        auto sam = std::unique_ptr<ESP8266SAM>(new ESP8266SAM);
        sam->Say(audioOut.get(), text);
        setCPUFast(false);
#ifdef T_LORA_PAGER
        io.digitalWrite(EXPANDS_AMP_EN, LOW);
#endif
    }

  protected:
    int32_t runOnce() override
    {
        canSleep = true;
        if (i2sRtttl != nullptr && i2sRtttl->isRunning()) {
            canSleep = false;
            i2sRtttl->loop();
            return 20;
        }
        return AUDIO_THREAD_INTERVAL_MS;
    }

  private:
    static constexpr int kBeepRate = 22050;
    static constexpr int kI2sPort = 1;

    void initOutput()
    {
        // Larger DMA so a two-note phrase fits without mid-queue underrun waits.
        audioOut = std::unique_ptr<AudioOutputI2S>(new AudioOutputI2S(kI2sPort, AudioOutputI2S::EXTERNAL_I2S, 16));
        audioOut->SetPinout(DAC_I2S_BCK, DAC_I2S_WS, DAC_I2S_DOUT, DAC_I2S_MCLK);
        audioOut->SetGain(0.2);
    }

    void ensureI2s()
    {
        if (!audioOut)
            return;
        audioOut->SetRate(kBeepRate);
        audioOut->SetBitsPerSample(16);
        audioOut->SetChannels(2);
        if (audioOut->begin())
            i2sStarted = true;
    }

    static uint32_t msToSamples(uint16_t ms)
    {
        return (uint32_t)kBeepRate * (uint32_t)ms / 1000u;
    }

    void writeSample(int16_t v)
    {
        if (!audioOut)
            return;
        int16_t s[2] = {v, v};
        while (!audioOut->ConsumeSample(s))
            delay(1);
    }

    void queueSilence(uint32_t n)
    {
        for (uint32_t i = 0; i < n; i++)
            writeSample(0);
    }

    void queueSine(float hz, uint32_t n, float amp)
    {
        if (n == 0)
            return;
        // Short attack/release so segment edges stay soft (CommPuter relies on
        // lead/tail silence; we add a few ms of envelope inside each note too).
        uint32_t att = msToSamples(4);
        uint32_t rel = msToSamples(8);
        if (att + rel > n) {
            att = n / 4;
            rel = n / 4;
        }
        const float twoPiF = 2.0f * (float)M_PI * hz / (float)kBeepRate;
        for (uint32_t i = 0; i < n; i++) {
            float env = 1.0f;
            if (i < att)
                env = (float)i / (float)att;
            else if (i >= n - rel)
                env = (float)(n - i) / (float)rel;
            writeSample((int16_t)(sinf(twoPiF * (float)i) * env * amp));
        }
    }

    std::unique_ptr<AudioGeneratorRTTTL> i2sRtttl = nullptr;
    std::unique_ptr<AudioOutputI2S> audioOut = nullptr;
    std::unique_ptr<AudioFileSourcePROGMEM> rtttlFile = nullptr;

    bool i2sStarted = false;
    uint32_t beepUntilMs = 0;
};

#endif
