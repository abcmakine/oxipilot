#!/usr/bin/env perl
# SPDX-License-Identifier: BSD-3-Clause
#
# The release script's byte work (tools/release.sh), no port opened:
#
#     perl tools/release/image.pl crc <file>
#         prints "<size> <crc32>": the file's length in bytes and its
#         CRC-32 (IEEE 802.3: polynomial 0xEDB88320, register starting at
#         0xFFFFFFFF, final inversion; what zip, 7-Zip and `crc32` print),
#         eight lower-case hex digits.
#
#     perl tools/release/image.pl merge <out.bin> <out.hex> <addr>=<file>...
#         lays the files at their flash addresses into one image: <out.bin>
#         from the lowest address to the end of the highest file, the gaps
#         filled with 0xFF (erased flash); <out.hex> as Intel HEX with the
#         files' bytes only (no gap records). Refuses files that overlap.
#         Prints "<base> <size>" of the .bin.
use strict;
use warnings;

my $cmd = shift @ARGV // '';
if ($cmd eq 'crc') {
    my ($f) = @ARGV;
    die "usage: image.pl crc <file>\n" unless defined $f;
    my $b = slurp($f);
    printf "%d %08x\n", length $b, crc32($b);
} elsif ($cmd eq 'merge') {
    my ($bin, $hex, @parts) = @ARGV;
    die "usage: image.pl merge <out.bin> <out.hex> <addr>=<file>...\n" unless defined $hex && @parts;
    my @seg;
    for my $p (@parts) {
        my ($a, $f) = $p =~ /^(0x[0-9a-fA-F]+|\d+)=(.+)$/ or die "image.pl: `$p` is not <addr>=<file>\n";
        push @seg, { addr => ($a =~ /^0x/ ? hex($a) : $a), file => $f, data => slurp($f) };
    }
    @seg = sort { $a->{addr} <=> $b->{addr} } @seg;
    for my $i (1 .. $#seg) {
        my ($p, $q) = @seg[ $i - 1, $i ];
        die sprintf("image.pl: %s (0x%08x..0x%08x) overlaps %s at 0x%08x\n",
            $p->{file}, $p->{addr}, $p->{addr} + length $p->{data}, $q->{file}, $q->{addr})
            if $p->{addr} + length($p->{data}) > $q->{addr};
    }
    my $base = $seg[0]{addr};
    my $img = '';
    for my $s (@seg) {
        $img .= "\xFF" x ($s->{addr} - $base - length $img);
        $img .= $s->{data};
    }
    spew($bin, $img);
    my $out = '';
    my $upper = -1;
    for my $s (@seg) {
        my ($d, $at) = ($s->{data}, 0);
        while ($at < length $d) {
            my $addr = $s->{addr} + $at;
            if (($addr >> 16) != $upper) {
                $upper = $addr >> 16;
                $out .= record(0, 4, pack('n', $upper));
            }
            # A record stays inside its 64 KB page and holds at most 16 bytes.
            my $n = 16;
            $n = 0x10000 - ($addr & 0xFFFF) if 0x10000 - ($addr & 0xFFFF) < $n;
            $n = length($d) - $at if length($d) - $at < $n;
            $out .= record($addr & 0xFFFF, 0, substr($d, $at, $n));
            $at += $n;
        }
    }
    $out .= ":00000001FF\n";
    spew($hex, $out);
    printf "0x%08x %d\n", $base, length $img;
} else {
    die "usage: image.pl crc <file> | merge <out.bin> <out.hex> <addr>=<file>...\n";
}

sub record {
    my ($addr, $type, $data) = @_;
    my $r = pack('CnC', length $data, $addr, $type) . $data;
    my $sum = 0;
    $sum += $_ for unpack('C*', $r);
    return ':' . uc(unpack('H*', $r)) . sprintf("%02X\n", (-$sum) & 0xFF);
}

sub crc32 {
    my ($b) = @_;
    my @t;
    for my $i (0 .. 255) {
        my $c = $i;
        $c = $c & 1 ? 0xEDB88320 ^ ($c >> 1) : $c >> 1 for 1 .. 8;
        $t[$i] = $c;
    }
    my $r = 0xFFFFFFFF;
    $r = $t[ ($r ^ $_) & 0xFF ] ^ ($r >> 8) for unpack('C*', $b);
    return $r ^ 0xFFFFFFFF;
}

sub slurp {
    my ($f) = @_;
    open(my $h, '<:raw', $f) or die "$f: $!\n";
    local $/;
    my $b = <$h>;
    close $h;
    return $b // '';
}

sub spew {
    my ($f, $b) = @_;
    open(my $h, '>:raw', $f) or die "$f: $!\n";
    print $h $b;
    close $h;
}
