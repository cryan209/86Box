# Slow modem downloads on macOS

A host TCP sender can finish long before a dial-up guest drains the response.
After the sender's FIN_WAIT_2 timeout, Darwin can report ECONNRESET on the
receiving socket even after delivering the entire response. libslirp 4.9.7
normally propagates that reset immediately, discarding bytes still queued for
the guest. The patch records CLOSE_WAIT on each TCP socket. Only a socket
that has seen a FIN can treat a subsequent ECONNRESET or ENOTCONN as EOF.
A reset before FIN retains the usual error path.

## Build a private dependency

Use the normal macOS build prerequisites plus Meson and Ninja. Run from
the 86Box root. Set b to the build directory for your configuration.
The script checks the archive digest and runs the upstream tests before
installing into the private prefix.

```sh
b="$PWD/build"
mkdir -p "$b"
curl -fL https://gitlab.freedesktop.org/slirp/libslirp/-/archive/v4.9.7/libslirp-v4.9.7.tar.gz -o "$b/libslirp-v4.9.7.tar.gz"
sh scripts/build-slirp-macos.sh "$b/modem-slirp" "$b/libslirp-v4.9.7.tar.gz"
export PKG_CONFIG_PATH="$b/modem-slirp/lib/pkgconfig:${PKG_CONFIG_PATH:-}"
cmake -S . -B "$b" -U 'SLIRP_*' -U '__pkg_config_checked_SLIRP' -U 'pkgcfg_lib_SLIRP_*'
cmake --build "$b"
otool -L "$b/src/86Box.app/Contents/MacOS/86Box" | grep slirp
```

Check that the loaded library is under modem-slirp. Keep this prefix with
the build. Fresh configurations that select the stock library lack the fix.

## Guest regression

Use Windows 95 Dial-Up Networking on the V.92 Courier. Serve a 1 MiB
incompressible response with Content-Length over loopback HTTP/1.0 and
close immediately. Verify the saved file against the host bytes, hang up,
wait for RAS handle release, and redial after ten seconds. Repeat for three
calls each with accelerated mode disabled and enabled. Check for RAS 602,
Winsock 10054 and truncated files even when the HTTP status was successful.
