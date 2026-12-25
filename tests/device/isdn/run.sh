#!/bin/sh
# Tests of the ISDN terminal adapter and the AVM B1, over SIP on this machine.
# run.sh <build directory> [sip_v90_modem], the latter as a far end that is not this code.
set -e
here=$(cd "$(dirname "$0")" && pwd); src=$here/../../../src; build=$(cd "$1" && pwd); export V90MODEM="$2"
work=$(mktemp -d); cd "$work"; echo "logs in $work"
inc="-I$src/include -I$build/src/include -I$src/char -I$src/device/modem/v90modem"
cc -O2 -c $inc "$src/device/modem/modem_crypto.c"
for f in char/char_courier_sip char/char_isdn_ta device/isdn/isdn_b1 device/isdn/isdn_capi device/isdn/isdn_x75; do c++ -std=c++20 -O2 -c $inc "$src/$f.cpp" & done; wait
lib=$build/src/device/modem/v90modem/libv90modem.a
line="modem_crypto.o char_courier_sip.o"
c++ -std=c++20 -O2 $inc "$here/isdn_ta_test.cpp" $line char_isdn_ta.o "$lib" -o ta &
c++ -std=c++20 -O2 $inc "$here/isdn_ta_peer_test.cpp" $line char_isdn_ta.o "$lib" -o peer &
c++ -std=c++20 -O2 "$here/isdn_x75_test.cpp" isdn_x75.o -o x75 &
c++ -std=c++20 -O2 $inc "$here/isdn_b1_test.cpp" $line isdn_b1.o isdn_capi.o isdn_x75.o -o b1 & wait
t() { name=$1; shift; if "$@" > "$name.log" 2>&1; then echo "ok   $name"; else echo "FAIL $name"; touch failed; fi; }
for p in 0 1 2 3 4; do PORT=$((30000 + p * 10)) t ta-$p ./ta $p 40000 & done
PORT=30060 t ta-g711 ./ta 0 40000 g711 &
t b1-hdlc ./b1 hdlc 30100 & t x75 ./x75 1 & t b1-x75 ./b1 x75 30800 & t b1-x75e ./b1 x75e 30900 & t b1-x75l ./b1 x75l 31000 & t b1-speech ./b1 speech 30200 & t b1-offer ./b1 offer 31100 & t b1-two ./b1 two 31200 & t b1-busy ./b1 busy 31300 &
if [ -n "$V90MODEM" ]; then
    t b1-peer ./b1 peer 30300 &
    t peer-ppp ./peer 0 30400 "+MS=CLEAR,0" & t peer-v120 ./peer 1 30500 "+MS=V120,0" &
    t peer-v120a ./peer 2 30600 "+MS=V120,0" & t peer-v110 ./peer 3 30700 "+MS=V110,0,38400,38400" &
fi
wait; test ! -e failed
