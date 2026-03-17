#!/bin/bash
echo "--- Monitoring Power (Press CTRL+C to stop) ---"

# Store the previous value to detect changes
LAST_VAL=""

while true; do
    # Get the hex value (e.g., throttled=0x50000)
    RAW=$(vcgencmd get_throttled)
    # Extract just the hex part (e.g., 0x50000)
    HEX=${RAW#*=}

    # Get Timestamp
    TIME=$(date "+%H:%M:%S.%2N")

    # Decode for human readability
    MSG=""
    if [ "$HEX" == "0x0" ]; then
        MSG="OK"
    elif [ "$HEX" == "0x50000" ]; then
        MSG="[WARN] History of Undervoltage (Stable Now)"
    elif [ "$HEX" == "0x50005" ]; then
        MSG="[CRITICAL] ACTIVE UNDERVOLTAGE! (Voltage is Low NOW)"
    else
        MSG="Unknown Code: $HEX"
    fi

    # Print only if the status changes OR if it's CRITICAL
    if [ "$HEX" != "$LAST_VAL" ] || [ "$HEX" == "0x50005" ]; then
         echo "$TIME : $HEX -> $MSG"
    fi

    LAST_VAL=$HEX
    sleep 0.05 # Check 20 times per second
done

