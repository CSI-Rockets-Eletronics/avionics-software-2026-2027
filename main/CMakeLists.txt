idf_component_register(SRCS
                        "avionics.cpp"
                        "comms.cpp"
                        "main.cpp"
                    INCLUDE_DIRS "include" "devices"
                    REQUIRES ADS131M08_ESP32 PUADS124S08 thermocouple FDC2214 ESP32Servo)
