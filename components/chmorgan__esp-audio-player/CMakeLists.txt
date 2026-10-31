
set(srcs
    "audio_player.cpp"
)

set(includes
    "include"
)

set(requires "")

if(CONFIG_AUDIO_PLAYER_ENABLE_MP3)
    list(APPEND srcs "audio_mp3.cpp")
endif()

# Determine the mp3 decoder component name. When both components are placed
# as local components their names come from the folder name
# (chmorgan__esp-libhelix-mp3). Fall back to the plain managed name otherwise.
if(EXISTS "${CMAKE_CURRENT_LIST_DIR}/../chmorgan__esp-libhelix-mp3/CMakeLists.txt")
    list(APPEND requires "chmorgan__esp-libhelix-mp3")
else()
    list(APPEND requires "esp-libhelix-mp3")
endif()

if(CONFIG_AUDIO_PLAYER_ENABLE_WAV)
    list(APPEND srcs "audio_wav.cpp")
endif()

idf_component_register(SRCS "${srcs}"
                       REQUIRES "${requires}"
                       INCLUDE_DIRS "${includes}"
                       REQUIRES driver
)
