idf_component_register(
    SRCS
        "main.c"
        "att1_protocol.c"
        "att1_state.c"
        "att1_transport.c"
        "att1_storage.c"
        "att1_storage_internal.c"
        "att1_storage_psram.c"
    INCLUDE_DIRS ".")

# ESP-IDF prebuilt libnet80211 exports ieee80211_raw_frame_sanity_check as
# weak on some targets (e.g. C3) but strong on others. The strong override in
# main.c must win on every target without patching the installed IDF
# libraries. main is linked before libnet80211, so GNU ld keeps our version
# while this option suppresses the duplicate-definition error.
target_link_options(${COMPONENT_LIB} INTERFACE "-Wl,--allow-multiple-definition")
