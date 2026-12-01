#!/usr/bin/env perl
# SPDX-License-Identifier: BSD-3-Clause
#
# The local website's board pages (decision of 2026-12-02), generated:
#
#     perl tools/release/site.pl
#
# Reads every boards/*.toml, the manifest tools/release.sh wrote for it
# (target/release/<uid>/manifest.json, if there is one) and the board's row
# in docs/hardware-status.md, and writes site/boards/<uid>.html, one page
# per board, and site/boards/index.html. The download links point into
# target/release/ of the same checkout: the site stays local and the
# built files are not committed. No board is named here. Re-run it after
# tools/release.sh or after a board file or the hardware status changes.
use strict;
use warnings;
use JSON::PP;
use File::Basename qw(basename);

my $root = $0 =~ m{^(.*)/tools/release/[^/]+$} ? $1 : '.';
chdir $root or die "$root: $!\n";
mkdir 'site/boards' unless -d 'site/boards';

my %bench = bench_rows('docs/hardware-status.md');
my @boards;
for my $file (sort glob('boards/*.toml')) {
    my $b = board($file);
    my $m = "target/release/$b->{uid}/manifest.json";
    $b->{manifest} = -f $m ? JSON::PP->new->decode(slurp($m)) : undef;
    $b->{bench} = $bench{$file};
    push @boards, $b;
    spew("site/boards/$b->{uid}.html", page($b));
    print "site/boards/$b->{uid}.html\n";
}
spew('site/boards/index.html', index_page(@boards));
print "site/boards/index.html\n";

# The few keys a page needs from a board file.
sub board {
    my ($file) = @_;
    my ($sec, %v) = ('');
    for (split /\n/, slurp($file)) {
        if (/^\[([^\]]+)\]/) { $sec = $1; next }
        next unless /^(\w+)\s*=\s*(.*?)\s*(?:#.*)?$/;
        my ($k, $val) = ($1, $2);
        $val =~ s/^"(.*)"$/$1/;
        $v{"$sec.$k"} //= $val;
    }
    my $uid = $v{'board.uid'} // basename($file, '.toml');
    return {
        file => $file,
        uid => $uid,
        name => $v{'board.name'} // $uid,
        mcu => $v{'board.mcu'} // '',
        rom_entry => $v{'boot.rom_entry'},
        interim => $v{'boot.interim.loader'},
        app_offset => $v{'board.app_offset'},
    };
}

# docs/hardware-status.md, table "Boards": board file -> "On the bench".
sub bench_rows {
    my ($f) = @_;
    my %r;
    return %r unless -f $f;
    for (split /\n/, slurp($f)) {
        next unless /^\|/;
        my @c = map { s/^\s+|\s+$//gr } split /\|/;
        shift @c;
        next unless @c >= 4 && $c[1] =~ /`(boards\/[^`]+\.toml)`/;
        $r{$1} = $c[3];
    }
    return %r;
}

sub page {
    my ($b) = @_;
    my $m = $b->{manifest};
    my $u = $b->{uid};
    my $h = head("$b->{name}: Oxipilot downloads",
        "Oxipilot release files for the $b->{name}: with and without the bootloader.");
    $h .= "    <section class=\"hero board-hero\">\n      <div class=\"wrap\">\n";
    $h .= "        <p class=\"crumb\"><a href=\"index.html\">Boards</a></p>\n";
    $h .= "        <h1>" . esc($b->{name}) . "</h1>\n";
    $h .= "        <p class=\"notice\"><strong>Local page.</strong> The download links open files built in this checkout by <code>bash tools/release.sh</code> (in <code>target/release/" . esc($u) . "/</code>); they are not published anywhere.</p>\n";
    $h .= "      </div>\n    </section>\n\n";

    # Facts.
    my $flash = $m ? human($m->{chip}{flash_bytes}) : '';
    my $bl = $m ? $m->{bootloader}{detail} : bootloader_from_file($b);
    $h .= section('board', 'The board', 'band',
        "<div class=\"table-wrap\">\n          <table>\n            <tbody>\n"
            . row('Board file', '<code>' . esc($b->{file}) . '</code>')
            . row('MCU', '<code>' . esc($b->{mcu}) . '</code>' . ($m && $m->{chip}{family} ? ' (family <code>' . esc($m->{chip}{family}) . '</code>)' : ''))
            . row('Flash', $flash ? esc($flash) : 'not read (no release built)')
            . row('Bootloader', esc($bl))
            . row('ROM loader entry', esc(rom_text($b->{rom_entry})))
            . "            </tbody>\n          </table>\n        </div>");

    # Downloads.
    my $d;
    if (!$m) {
        $d = "<p>Nothing built for this board in this checkout. Run <code>bash tools/release.sh</code>, then <code>perl tools/release/site.pl</code>.</p>";
    } elsif (!$m->{built}) {
        $d = "<p><strong>Not built:</strong> " . esc($m->{not_built_reason}) . ".</p>";
    } else {
        $d = "<p>Version " . esc($m->{version}) . ", commit <code>" . esc($m->{commit}) . "</code>"
            . ($m->{dirty} ? ' (with uncommitted changes)' : '') . ", built " . esc($m->{date})
            . ". The CRC is CRC-32 (the one zip and 7-Zip print).</p>\n";
        $d .= "        <div class=\"table-wrap\">\n          <table class=\"files\">\n"
            . "            <thead><tr><th scope=\"col\">File</th><th scope=\"col\">What it is</th><th scope=\"col\">Address</th><th scope=\"col\">Size</th><th scope=\"col\">CRC-32</th></tr></thead>\n            <tbody>\n";
        for my $f (@{ $m->{files} }) {
            $d .= "              <tr><th scope=\"row\"><a href=\"../../target/release/" . esc($u) . "/" . esc($f->{name}) . "\" download>" . esc($f->{name}) . "</a></th>"
                . "<td>" . esc($f->{role}) . "</td><td><code>" . esc($f->{address}) . "</code></td>"
                . "<td>" . esc(human($f->{size})) . "</td><td><code>" . esc($f->{crc32}) . "</code></td></tr>\n";
        }
        $d .= "            </tbody>\n          </table>\n        </div>\n";
        $d .= $m->{with_bl}
            ? "        <p>The <code>-with-bl</code> files hold OxiBoot ("
                . esc(human($m->{oxiboot}{size})) . " at <code>" . esc($m->{oxiboot}{address}) . "</code>, CRC <code>" . esc($m->{oxiboot}{crc32})
                . "</code>), the board image and the firmware, each at its address; the <code>.bin</code> fills the gaps with 0xFF.</p>"
            : "        <p><strong>No file with the bootloader:</strong> " . esc($m->{with_bl_reason}) . ".</p>";
    }
    $h .= section('downloads', 'Downloads', '', $d);

    # Which file.
    my $has_wbl = $m && $m->{with_bl};
    my $kind = $m ? $m->{bootloader}{kind} : '';
    my $nowbl = $m && !$m->{with_bl} ? ' This board has no such file: ' . esc($m->{with_bl_reason}) . '.' : '';
    my @w;
    push @w, item(scalar($kind ne '' && $kind ne 'none' ? 1 : 0),
        "<strong>The board already has a bootloader</strong>"
            . ($kind eq 'oxiboot' ? ' (OxiBoot is installed)' : $kind eq 'interim' ? ' (the one it shipped with)' : $kind eq 'maker' ? " (the maker's)" : '')
            . ": take the file without the bootloader and load it through OxiDeck"
            . ($kind eq 'interim' ? ' (the <code>.apj</code>)' : $kind eq 'oxiboot' ? ' (the <code>.bin</code> into the firmware region, the <code>-board.oxb</code> into the board region)' : '') . '.');
    push @w, item(scalar(defined $b->{rom_entry} && $b->{rom_entry} =~ /^(button|pads)$/ ? 1 : 0),
        "<strong>A BOOT button or pads, and no bootloader yet:</strong> take the <code>-with-bl</code> file and write it from address 0 through the chip's ROM DFU loader (hold the button, or bridge the pads, at power-up)."
            . (defined $b->{rom_entry} && $b->{rom_entry} =~ /^(button|pads)$/ ? $nowbl : ''));
    push @w, item(scalar(defined $b->{rom_entry} && $b->{rom_entry} eq 'none' ? 1 : 0),
        "<strong>No BOOT button, like the Cube:</strong> the ROM loader cannot be reached by hand. Write the <code>-with-bl</code> file through SWD, or later through OxiBoot's installer (ADR-0042 OB6/OB7)."
            . (defined $b->{rom_entry} && $b->{rom_entry} eq 'none' ? $nowbl : ''));
    $h .= section('which', 'Which file do I need', 'band',
        "<ul class=\"which\">\n" . join('', @w) . "        </ul>\n        <p class=\"note\">Marked <span class=\"tag\">this board</span>: the cases this board's file describes.</p>");

    # Hardware.
    my $hw = "<p class=\"notice\"><strong>Not verified on hardware:</strong> these release files were built by a script and none of them has been loaded on a board; a <code>-with-bl</code> image (bootloader, board image and firmware in one file) has not been written to any board yet.</p>\n";
    $hw .= "        <p>What has run on this board (from <code>docs/hardware-status.md</code>): "
        . ($b->{bench} ? esc(plain($b->{bench})) : 'the board is not in the hardware status table: never run on hardware') . "</p>";
    $h .= section('hardware', 'On hardware', '', $hw);
    return $h . foot();
}

sub index_page {
    my @b = @_;
    my $h = head('Boards: Oxipilot downloads', 'Oxipilot release files per board, with and without the bootloader.');
    $h .= "    <section class=\"hero board-hero\">\n      <div class=\"wrap\">\n        <h1>Boards</h1>\n"
        . "        <p class=\"lead\">One page per board file, with the firmware with and without the bootloader.</p>\n"
        . "        <p class=\"notice\"><strong>Local pages.</strong> Generated by <code>perl tools/release/site.pl</code> from <code>boards/*.toml</code> and the manifests of <code>bash tools/release.sh</code>; nothing here has been loaded on a board as a release file.</p>\n"
        . "      </div>\n    </section>\n\n";
    my $t = "<div class=\"table-wrap\">\n          <table>\n            <thead><tr><th scope=\"col\">Board</th><th scope=\"col\">MCU</th><th scope=\"col\">Bootloader</th><th scope=\"col\">With bootloader</th></tr></thead>\n            <tbody>\n";
    for my $b (@b) {
        my $m = $b->{manifest};
        my $wbl = !$m ? 'not built' : !$m->{built} ? 'not built' : $m->{with_bl} ? 'yes' : 'no';
        $t .= "              <tr><th scope=\"row\"><a href=\"" . esc($b->{uid}) . ".html\">" . esc($b->{name}) . "</a></th>"
            . "<td><code>" . esc($b->{mcu}) . "</code></td><td>" . esc($m ? $m->{bootloader}{detail} : bootloader_from_file($b)) . "</td><td>" . esc($wbl) . "</td></tr>\n";
    }
    $t .= "            </tbody>\n          </table>\n        </div>";
    $h .= section('boards', 'All boards', 'band', $t);
    return $h . foot();
}

sub bootloader_from_file {
    my ($b) = @_;
    return "the bootloader it shipped with ($b->{interim})" if defined $b->{interim};
    return "the maker's bootloader, kept below board.app_offset $b->{app_offset}" if defined $b->{app_offset};
    return 'OxiBoot or none, by the MCU table (no release built)';
}

sub rom_text {
    my ($r) = @_;
    return 'not named in the board file' unless defined $r;
    return 'a BOOT button held at power-up' if $r eq 'button';
    return 'two BOOT pads bridged at power-up' if $r eq 'pads';
    return 'none reachable by hand' if $r eq 'none';
    return $r;
}

sub item {
    my ($here, $text) = @_;
    return "          <li" . ($here ? ' class="here"' : '') . ">" . ($here ? '<span class="tag">this board</span> ' : '') . "$text</li>\n";
}

sub row { "              <tr><th scope=\"row\">$_[0]</th><td>$_[1]</td></tr>\n" }

sub section {
    my ($id, $title, $class, $body) = @_;
    return "    <section id=\"$id\"" . ($class ? " class=\"$class\"" : '') . ">\n      <div class=\"wrap\">\n        <h2>$title</h2>\n        $body\n      </div>\n    </section>\n\n";
}

sub head {
    my ($title, $desc) = @_;
    return <<"EOT";
<!DOCTYPE html>
<!-- SPDX-License-Identifier: BSD-3-Clause -->
<!-- Generated by tools/release/site.pl: edit the generator, not this file. -->
<html lang="en">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <meta name="color-scheme" content="light dark">
  <title>${\ esc($title)}</title>
  <meta name="description" content="${\ esc($desc)}">
  <link rel="icon" href="../logo.svg" type="image/svg+xml">
  <link rel="stylesheet" href="../style.css">
</head>
<body>
  <a class="skip" href="#main">Skip to content</a>
  <header class="top">
    <div class="wrap top-row">
      <a class="brand" href="../index.html"><img src="../logo.svg" alt="" width="32" height="32"><span>Oxipilot</span></a>
      <nav aria-label="Main">
        <ul>
          <li><a href="index.html">Boards</a></li>
          <li><a href="../index.html">Home</a></li>
          <li><a href="https://github.com/abcmakine/oxipilot">GitHub</a></li>
        </ul>
      </nav>
    </div>
  </header>

  <main id="main">
EOT
}

sub foot {
    return <<"EOT";
  </main>

  <footer>
    <div class="wrap">
      <p>Oxipilot is released under the BSD-3-Clause licence. This page was generated by <code>tools/release/site.pl</code>; it has no scripts, no trackers and no external resources.</p>
    </div>
  </footer>
</body>
</html>
EOT
}

# Markdown cell to plain text: links to their text, code marks dropped.
sub plain {
    my ($s) = @_;
    $s =~ s/\[([^\]]*)\]\([^)]*\)/$1/g;
    $s =~ s/[`*]//g;
    return $s;
}

sub human {
    my ($n) = @_;
    return '' unless defined $n && $n =~ /^\d+$/;
    return sprintf('%d MB', $n / 1048576) if $n >= 1048576 && $n % 1048576 == 0;
    return sprintf('%d bytes (%.1f KB)', $n, $n / 1024) if $n >= 1024;
    return "$n bytes";
}

sub esc {
    my ($s) = @_;
    $s //= '';
    $s =~ s/&/&amp;/g;
    $s =~ s/</&lt;/g;
    $s =~ s/>/&gt;/g;
    $s =~ s/"/&quot;/g;
    return $s;
}

sub slurp {
    my ($f) = @_;
    open(my $h, '<:encoding(UTF-8)', $f) or die "$f: $!\n";
    local $/;
    my $s = <$h>;
    close $h;
    return $s // '';
}

sub spew {
    my ($f, $s) = @_;
    open(my $h, '>:encoding(UTF-8)', $f) or die "$f: $!\n";
    print $h $s;
    close $h;
}
