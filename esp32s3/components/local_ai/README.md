# Local AI command recognition

This component initializes ESP-SR 2.6.2 MultiNet model `mn7_en` when requested
by the active-mode peripheral manager, registers predefined English commands,
and consumes mono signed PCM16 frames supplied by the existing AFE fetch task.
It does not access the microphone or perform application actions.

## Vocabulary and IDs

The command table is in `local_ai.c`. IDs are returned unchanged in
`local_ai_command_event_t`.

| ID | Command |
|---:|---|
| 1 | MOVE FORWARD |
| 2 | MOVE BACK |
| 3 | TURN LEFT |
| 4 | TURN RIGHT |
| 5 | STOP |
| 6 | BE HAPPY |
| 7 | BE SAD |
| 8 | BE ANGRY |
| 9 | BE SURPRISED |
| 10 | GO TO SLEEP |
| 11 | WAKE UP |
| 12 | ENJOY |

This firmware uses the runtime `esp_mn_commands_alloc()`,
`esp_mn_commands_add()`, and `esp_mn_commands_update()` APIs instead of
changing ESP-SR's model-package command files. For the selected quantized
MultiNet7 English model, `esp_mn_commands_add()` runs the packaged Flite
grapheme-to-phoneme converter; command strings are plain English text and do
not need manually supplied phonemes.

In the installed ESP-SR 2.6.2 headers, the command-list API defines a maximum
of 400 phrases and phrase lengths of 2 through 63 characters. The ESP-SR
README describes MultiNet's supported vocabulary as up to 300 commands. This
component uses only 12 phrases, well below either limit.

ESP-SR's tool README describes English command text files as one command per
line (`command_id command_sentence`). Its staged FST file uses comma-separated
ID, uppercase phrase, and phoneme fields. Neither package file is edited here:
runtime registration is used so the model partition and packaged model files
remain unchanged.

## Audio and timeout

The AFE and MultiNet interfaces are both checked at initialization for a
16 kHz sample rate. The AFE output is mono PCM16; its runtime frame length is
validated, then its samples are accumulated to the runtime MultiNet input
frame size. Only the AFE fetch task calls the processing API.

After WakeNet activation, the peripheral manager prepares MultiNet outside the
AFE fetch task. When active mode enables MultiNet, WakeNet starts one
five-second command-listening window. Standby disables and clears command
listening while WakeNet continues operating. MultiNet's
`ESP_MN_STATE_TIMEOUT` also ends that window. On recognition or timeout,
MultiNet state is cleaned and the AFE/WakeNet pipeline continues uninterrupted.
Recognized IDs are delivered through a FreeRTOS queue.

The OLED starts off. WakeNet turns it on and restores normal blinking without
stopping the audio pipeline. The application displays IDs 6-9 for four seconds,
then restores normal blinking. ID 10 transitions the robot to standby: command
listening is disabled, peripheral processing stops, sensors are put into
standby, and the OLED is powered off. ID 11 restores normal blinking while the
display is on. Touch processing is active only after WakeNet activation.
