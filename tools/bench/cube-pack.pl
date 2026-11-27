#!/usr/bin/env perl
# SPDX-License-Identifier: BSD-3-Clause
#
# cube-pack.pl <x.apj> <x.image.bin>: the raw image an .apj carries
# (fwstamp apj: base64 of a zlib stream of stored deflate blocks), and
# beside it, without the ".image.bin", <x>.crc and <x>.board_id: the CRC
# the PX4-style serial bootloader computes over its whole application area
# (the image padded with 0xFF to image_maxsize; CRC-32 polynomial
# 0xEDB88320, register starting at 0, no final inversion) and the board id
# the bootloader must report. Opens no port.
use strict;
use warnings;
use MIME::Base64 qw(decode_base64);

my ($apj, $out) = @ARGV;
die "usage: cube-pack.pl <x.apj> <x.image.bin>\n" unless defined $out && $out =~ /\.image\.bin$/;
open(my $h, '<', $apj) or die "$apj: $!\n";
my $json = do { local $/; <$h> };
close $h;
my %f;
for my $k (qw(board_id image_size image_maxsize)) {
    $json =~ /"$k"\s*:\s*(\d+)/ or die "$apj: no $k\n";
    $f{$k} = $1;
}
$json =~ /"image"\s*:\s*"([^"]*)"/ or die "$apj: no image\n";
my $z = decode_base64($1);

# zlib header (deflate), then stored blocks only (fwstamp writes no other kind).
die "$apj: image is not a zlib stream\n" unless length($z) >= 6 && (ord($z) & 0x0F) == 8;
my ($at, $img, $last) = (2, '', 0);
while (!$last) {
    my $hdr = ord(substr($z, $at, 1));
    $last = $hdr & 1;
    die "$apj: a compressed deflate block (only stored blocks are read)\n" if ($hdr >> 1) & 3;
    my ($len, $nlen) = unpack('vv', substr($z, $at + 1, 4));
    die "$apj: broken stored block at $at\n" if ($len ^ 0xFFFF) != $nlen;
    $img .= substr($z, $at + 5, $len);
    $at += 5 + $len;
}
die sprintf("%s: image is %d bytes, the apj says %d\n", $apj, length $img, $f{image_size})
    if length($img) != $f{image_size};
die "$apj: image length not a multiple of 4\n" if length($img) % 4;
die "$apj: image larger than image_maxsize\n" if length($img) > $f{image_maxsize};

my @t;
for my $i (0 .. 255) {
    my $c = $i;
    $c = $c & 1 ? 0xEDB88320 ^ ($c >> 1) : $c >> 1 for 1 .. 8;
    $t[$i] = $c;
}
my $r = 0;
$r = $t[ ($r ^ $_) & 0xFF ] ^ ($r >> 8) for unpack('C*', $img);
$r = $t[ ($r ^ 0xFF) & 0xFF ] ^ ($r >> 8) for 1 .. $f{image_maxsize} - length($img);

(my $stem = $out) =~ s/\.image\.bin$//;
for ([ $out, $img ], [ "$stem.crc", $r ], [ "$stem.board_id", $f{board_id} ]) {
    open(my $o, '>:raw', $_->[0]) or die "$_->[0]: $!\n";
    print $o $_->[1];
    close $o;
}
printf "%s: %d bytes, board id %d, crc 0x%08x over %d bytes\n", $out, length $img, $f{board_id}, $r,
    $f{image_maxsize};
