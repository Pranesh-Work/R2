idf_component_register(
    SRCS "voice_recognition.c"
    INCLUDE_DIRS "include"
    PRIV_REQUIRES esp-sr local_ai
)
