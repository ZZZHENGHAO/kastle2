/*
MIT License
Copyright (c) 2025 Bastl Instruments
*/

#include "common/core/Kastle2.hpp"
#include "common/testmode/VersionChainGenerator.hpp"
#include "apps/FxWitch/AppFxWitch.hpp"
#include "version_samples_app.hpp"

using namespace kastle2;

#define APP_VERSION "draft"

AppFxWitch app;

static void process_audio(q15_t *input, q15_t *output, size_t size)
{
    app.AudioLoop(input, output, size);
}

static void second_core()
{
    app.SecondCoreWorker();
}

static void midi_callback(midi::Message *msg)
{
    app.MidiCallback(msg);
}

int main()
{
    Kastle2::Init(VersionChainGenerator::Generate(version::fx_witch, APP_VERSION));
    Kastle2::RegisterApp(&app);
    app.Init();
    Kastle2::StartSecondCore(second_core);
    Kastle2::StartAudio(process_audio);
    Kastle2::SetAppMidiCallback(midi_callback);

    while (true)
    {
        Kastle2::ReadInputs();
        app.UiLoop();
    }

    return 0;
}
