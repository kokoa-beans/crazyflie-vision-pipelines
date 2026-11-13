# Bitcraze CPX transport source

The four files in `inc/` and `src/` are copied without edits from Bitcraze's
[`aideck-gap8-examples`](https://github.com/bitcraze/aideck-gap8-examples)
tag `2025.02`, commit `70b84590baa0a5fa7b98ea98842ed407de4dabd6`.
Their headers state GPL version 3. They provide the GAP8-to-ESP32 CPX transport
used by Bitcraze's FreeRTOS examples. The build script copies these files into
a temporary application tree; it does not change the shipped `application/`.
