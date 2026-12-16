# Runs on every reset, including every deep-sleep wake. Keep it empty of delays.
# The USB console grace (BOOT_GRACE_S, Ctrl-C for REPL) lives in main.py and only
# happens on a cold power-up / reset, not on deep-sleep wakes.
#
# Deep sleep drops native USB. To get the REPL: press RESET and hit Ctrl-C during
# the grace window, or power the board from USB (VBUS) with DEBUG_AWAKE_ON_VBUS = True
# (default) so it stays awake and prints instead of sleeping.
