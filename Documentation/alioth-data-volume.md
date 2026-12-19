# The data volume on alioth

/private/var is a memory filesystem: init mounts it empty at every boot and
fills it from the skeleton Darwin ships with.  Everything iOS keeps there -- the
TCC database with the applications' permissions, locationd's preferences, the
home screen's layout, application data -- is gone at the next boot unless it is
put somewhere first.  That is why the Weather widget asks for location again on
every boot, and every other first-run question with it.

## What the port already has

Two ways of keeping /private/var, both in this repository:

| Mechanism | Boot arguments | Where it is kept | Written by |
| --- | --- | --- | --- |
| var_store (init/var_store.c) | `var_store=1 ufs_write=1` | an archive in two slots of the *darwin* partition, past the Darwin volume and the cryptexes | the var_store program, at the end of the run (or every SECS) |
| var_apfs (init/init.c) | `var_apfs=1 ufs_write=1` | a real APFS container in the *darwin* partition from block 3145728 to its end | the kernel's APFS write path, committed as it goes |

Both need a **darwin partition**: the loader and the kernel take writes for one
partition alone, the port's own (board file `storage { }`), and only in it.
The keychain is left out of the var_store archive unless
`var_store_keychain=1` (nothing encrypts it in the flash).

## Why nothing of it happens on alioth

alioth has no darwin partition.  Its `board.dts` says so:

    //   storage { }  this phone has no darwin partition: its system image is an Android DSU image (the loader's
    //                partition "dsu", the kernel's /dev/ufs_dsu)

and a boot's log says the same:

    ufs: nothing takes writes: this board's file does not say which partition is the port's own (storage { })
    var_store: not asked to keep the data volume (var_store=1): nothing to watch

The second line is from `/hakios/bin/var_store watch &` in rc.jobs: the
command runs, but the boot line has no `var_store=1`, so it stops at once.
Even with the boot argument it could not save: `/dev/rufs_darwin` does not
exist on alioth.  The system image is an Android DSU image installed in
userdata; the loader exposes it to the kernel as the synthetic partition
`dsu` (block service), read only.

## The design: the room after the DSU image

A DSU image installed with room after it leaves that room at the end of the
`dsu` partition.  The image's APFS container says where it ends in its own
superblock (block 0: `NXSB`, its block size and block count), so both the
loader and the kernel can tell, each by itself, which blocks are the image's
and which are the room after it:

    [ 0 ................ container blocks ][ room after it ]
     the iOS system image (read only)      the data store

* The **loader** (arch/arm64/boot/src/ufs_service.c) reads block 0 of the DSU
  image when it registers the `dsu` partition.  A write request for that
  partition is served only for blocks at or after the container's end, and
  through `dsu_write()` -- the image's extents, each piece read back.  The
  rest of the image stays read only, as before.
* The **kernel** (drivers/board/ufs.c) reads the same block 0.  With
  `ufs_write=1` and no darwin partition, it makes `/dev/rufs_dsu` the write
  partition, with its first writable block at the container's end.
* **var_store** (init/var_store.c) uses `/dev/rufs_dsu` when `/dev/rufs_darwin`
  is not there.  It reads the container superblock and puts the store after
  it: the boot state's block, then two slots, each half of the rest.  The
  layout is discovered, not configured: the same image with more or less room
  needs no new boot argument.

Nothing of this is committed to the repository: the store lives on the phone,
in the DSU's room, and an image installed without room simply keeps nothing
(the messages say so and the boot goes on).

### Safety

* The window begins where the APFS container says it ends -- both sides check
  it independently -- so a write can never reach the system image.
* A DSU installed with no room after the container has an empty window:
  every write is refused.
* Two slots, the one not holding the newest good archive is written, its
  header first zeroed, the archive next, the header last, each with a CRC:
  a save cut short loses itself, not the last good one.
* The keychain stays out of the archive unless `var_store_keychain=1`.
  Nothing is encrypted in the flash, so it stays out by default.
* Reset: `var_store erase` forgets both slots (the next boot starts empty);
  reinstalling the DSU image forgets them too.

## What is kept, and what is not

Everything under /private/var the SKIP list does not name (runtime sockets,
swap, logs, the widget timelines, MobileGestalt's cache, the trash), and not
the keychain unless `var_store_keychain=1`.  That is where TCC's database
(the Weather widget's location question), SpringBoard's preferences and the
UserNotifications settings (Wallet's "Would Like to Send You
Notifications") live, so a question answered once stays answered.

To preseed an answer rather than give it on the first boot: boot once, answer
it, let the store save, and compare /private/var with the boot before it (over
SSH while it runs, or two saved archives unpacked on a host) to find the files
the answer wrote.  Put those files into the root image's `var/` directory
(root26-darwin.sh copies it over the skeleton) and the next data volume starts
with the answer already given.  The exact files are best found this way, not
guessed: the stores change between iOS releases.

## Installing the DSU with room

`gsi_tool install` reads exactly `--gsi-size` bytes of its standard input:
the image, then the room, as zeros.  `--gsi-size` may be larger than the
image; the image is written at the start of the logical partition and the room
after it is the store (2 GiB is enough for two ~1 GiB slots).

Install from the original system image (`/data/gsi/system27-*.apfs` on the
phone, or an image from the build server): a copy of the installed backing file
(`cp /data/gsi/dsu/alioth27/system_gsi.img.0000 …`) came out without the APFS
superblock at its start -- the bootloader mounted nothing and the loader found
no container -- so such a copy is not a source to install again.  `gsi_tool`
makes the DSU's own userdata image again; nothing of it is kept.

Add the size up in 64 bits.  Some Android shells do arithmetic in 32 bits,
where 4 986 109 952 + 2 147 483 648 wraps to -1 456 340 992 and `gsi_tool`
answers "Could not parse image size" -- after the old DSU has been deleted.
`awk` (floating point, exact below 2^53) or a literal does:

    IMG=/data/gsi/system27-modem.apfs            # the original image, not a copy of the installed one
    ROOM=2147483648
    SZ=$(awk -v a=$(wc -c < "$IMG") -v b=$ROOM 'BEGIN { printf "%.0f", a + b }')
    # or, for the 4 937 797 632-byte image with 2 GiB of room: SZ=7085281280
    { cat "$IMG"; dd if=/dev/zero bs=1048576 count=$((ROOM / 1048576)) 2>/dev/null; } | \
      gsi_tool install --install-dir=/data/gsi/dsu/alioth27 --gsi-size=$SZ --no-reboot

(The same image, more or less room, no other change.  Installing again is the
store's reset.)

## Test

Payload boot arguments: the usual ones plus `var_store=1 ufs_write=1`
(and, if the run is short, `var_save_ms=60000` so the save at the end is waited
for).

First boot, in the log:

    ufs: /dev/rufs_dsu takes writes, whole blocks from <N> on (<M> MB of it, the room after the DSU image's APFS container)
    var_store: /dev/rufs_dsu: the store at <N> MB, two slots of <M> MB (the room after the APFS container)
    var_store: watching: the volume is saved when the run ends

Then grant the location permission (Weather widget: "Allow While Using App")
and end the run in the orderly way (let `loader_return_after` expire, or
`oem stop`), not by pulling the power.  The log should then have:

    var_store: the run is ending: the data volume is asked for
    var_store: saving into slot 0 (slot 0 holds generation 0)
    var_store: slot 0: generation 1, <entries> entries, <bytes> bytes, crc ...
    var_store: the saver has finished after <ms> ms

Second boot, in the log:

    var_store: slot 0: generation 1 of <time>, <entries> entries, <bytes> bytes
    var_store: <dirs> directories, <files> files (<bytes> bytes), <links> links back in /private/var

and on the screen: the location question does not appear again (or appears
already answered in Settings > Privacy), the home screen layout is the one
left, and the same for the other first-run questions.

If a restored part keeps a boot from coming up, `var_store_skip=PATH,PATH`
leaves it out for one boot (which then does not save), to find it by halves.

### The first run on alioth (2026-12-19)

DSU installed from `/data/gsi/system27-modem.apfs` (4 937 797 632 B) plus 2 GiB of
zeros: `system_gsi.img.0000` 7 085 281 280 B.  (The audio-research image that was on
the phone had been lost to the broken copy of the backing file.)  The loader (with
`alioth-boot27-data2.img`) said:

    ufs: dsu: the APFS container ends at block 1205517: 524288 blocks (2048 MB) after it for the data volume

and init:

    var_store: /dev/rufs_dsu: the store at 4709 MB, two slots of 1023 MB (the room after the APFS container)
    var_store: no store yet: /private/var stays as init made it
    var_store: watching: the volume is saved when the run ends

At the end of the run (oem stop), the first save:

    var_store: saving into slot 0 (slot -1 holds generation 0)
    var_store: the keychain is left out (var_store_keychain=1 keeps it)
    var_store: slot 0: generation 1, 28842 entries, 878910472 bytes, crc 4b321cfa
    var_store: 213554 blocks into the flash, 1024 left alone (they held this already)
    var_store: the run is ending: the data volume is asked for
    var_store: the saver has finished after 24900 ms

The archive is 878 MB of the 1023 MB slot: a /private/var much larger than this
one does not fit, and the save would say so and keep the old generation.

The second boot read it back:

    var_store: /dev/rufs_dsu: the store at 4709 MB, two slots of 1023 MB
    var_store: slot 0: generation 1 of 1797693589 seconds, 28842 entries, 878910472 bytes
    var_store: 11332 directories, 5816 files (863855726 bytes), 13 links back in /private/var
    LaunchServices' database left for lsd to make again
    101 entries left out (the skipped directories, var_store_skip)

and then the boot went on as usual (38 of 38 checks), with `var_store: watching`
registering the next save.  `bootok: no boot state (not started from darwin)`
is expected on alioth: the boot guard is part of the darwin partition's boot
area, and there is no darwin partition.
