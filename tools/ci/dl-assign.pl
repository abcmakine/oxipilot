#!/usr/bin/env perl
# SPDX-License-Identifier: BSD-3-Clause
#
# Decision-log ids for the placeholder rows of a branch (see dl-assign.sh,
# which runs this from the repository root).
#
#   dl-assign.pl [BASE]     assign ids (the coordinator, before a merge)
#   dl-assign.pl --check    the placeholders are consistent (docs gate)
#   dl-assign.pl --final    no placeholder is left (docs gate, DOCS_FINAL=1)
#
# A placeholder is the token `DL-new`, alone or with a label of lower-case
# letters and digits (`DL-new-tiers`); anything else after the token's
# hyphen is refused in every mode, so it cannot slip past --final. A row of docs/decisions/*.md that
# opens with one is a new decision; its line in the index
# (docs/decision-log.md) opens with the same token, and every reference
# to it uses the same token. A bare placeholder may name one row only.
# A token right after a backtick is the placeholder's name in prose, not a
# placeholder, and is never replaced.
use strict;
use warnings;

my $mode = 'assign';
if (@ARGV && $ARGV[0] =~ /^--(check|final)$/) {
    $mode = $1;
    shift @ARGV;
}
my $base = shift(@ARGV) // 'origin/main';

# Built from pieces so that this file holds no placeholder itself.
my $tok = 'DL' . '-new';
my $re  = qr/(?<![`\w])\Q$tok\E(?:-([a-z0-9]+))?(?![\w-])/;
my $log = 'docs/decision-log.md';
my $dir = 'docs/decisions';

sub git {
    my @out = `git @_`;
    die "dl-assign: git @_ failed\n" if $?;
    chomp @out;
    return @out;
}

sub slurp {
    my ($f) = @_;
    open(my $h, '<:raw', $f) or die "dl-assign: $f: $!\n";
    local $/;
    my $t = <$h>;
    close $h;
    return $t;
}

sub spew {
    my ($f, $t) = @_;
    open(my $h, '>:raw', $f) or die "dl-assign: $f: $!\n";
    print $h $t;
    close $h;
}

# Every text file of the working tree (tracked or new) that holds the token.
my @cand = grep { -f $_ } git("grep -lI --untracked -F -e $tok");

# Every placeholder occurrence, outside backticks: file -> [line, label].
my %occ;
for my $f (@cand) {
    my $n = 0;
    for my $l (split /\n/, slurp($f)) {
        $n++;
        while ($l =~ /$re/g) {
            push @{ $occ{$f} }, [ $n, $1 // '' ];
        }
    }
}
my $count = 0;
$count += @{ $occ{$_} } for keys %occ;

# A token that looks like a placeholder but is not one (a label with a
# hyphen or a capital, `DL-new-fw5-params`) would be neither assigned nor
# refused by --final: refuse it in every mode.
my $loose = qr/(?<![`\w])\Q$tok\E(?:-[\w-]*)?/;
my @malformed;
for my $f (@cand) {
    my $n = 0;
    for my $l (split /\n/, slurp($f)) {
        $n++;
        while ($l =~ /$loose/g) {
            my $m = $&;
            push @malformed, "$f:$n: '$m' is not a placeholder (label: lower-case letters and digits, no hyphen)"
                unless $m =~ /\A$re\z/;
        }
    }
}
if (@malformed) {
    print STDERR "$_\n" for @malformed;
    print STDERR "dl-assign: malformed placeholder ids\n";
    exit 1;
}

if ($mode eq 'final') {
    if ($count) {
        for my $f (sort keys %occ) {
            print STDERR "$f:$_->[0]: placeholder decision-log id\n" for @{ $occ{$f} };
        }
        print STDERR "dl-assign: $count placeholder ids left: run tools/ci/dl-assign.sh first\n";
        exit 1;
    }
    print "dl-assign: no placeholder ids\n";
    exit 0;
}

# The placeholder rows, in file and line order, and the index lines.
my @rowfiles = sort glob("$dir/dl-*.md");
my (@rows, %row_of, %index_of, @errors);
for my $f (@rowfiles) {
    my $n = 0;
    for my $l (split /\n/, slurp($f)) {
        $n++;
        next unless $l =~ /^\| $re \|/;
        my $label = $1 // '';
        if (exists $row_of{$label}) {
            push @errors, "$f:$n: a second row with the placeholder of $row_of{$label}";
            next;
        }
        $row_of{$label} = "$f:$n";
        push @rows, $label;
    }
}
{
    my $n = 0;
    for my $l (split /\n/, slurp($log)) {
        $n++;
        next unless $l =~ /^\| $re \|/;
        $index_of{ $1 // '' } = "$log:$n";
    }
}
my $show = sub { $_[0] eq '' ? $tok : "$tok-$_[0]" };
for my $label (@rows) {
    push @errors, "$row_of{$label}: row " . $show->($label) . " has no line in the index ($log)"
        unless exists $index_of{$label};
}
for my $label (sort keys %index_of) {
    push @errors, "$index_of{$label}: index line " . $show->($label) . " has no row in $dir"
        unless exists $row_of{$label};
}
for my $f (sort keys %occ) {
    for my $o (@{ $occ{$f} }) {
        push @errors, "$f:$o->[0]: " . $show->($o->[1]) . " names no row"
            unless exists $row_of{ $o->[1] };
    }
}
if (@errors) {
    print STDERR "$_\n" for @errors;
    print STDERR "dl-assign: placeholder ids are inconsistent\n";
    exit 1;
}
if ($mode eq 'check') {
    printf "dl-assign: %d placeholder rows, %d references, consistent\n", scalar(@rows), $count;
    exit 0;
}
if (!@rows) {
    print "dl-assign: no placeholder rows, nothing to assign\n";
    exit 0;
}

# The highest id on the base and in the working tree.
my $max = 0;
system("git rev-parse --verify --quiet $base^{commit} >/dev/null") == 0
    or die "dl-assign: base $base is not a commit\n";
for my $f (git("ls-tree --name-only $base $dir/"), $log) {
    for my $l (git("show $base:$f")) {
        $max = $1 if $l =~ /^\| DL(\d+) \|/ && $1 > $max;
    }
}
for my $f (@rowfiles, $log) {
    for my $l (split /\n/, slurp($f)) {
        $max = $1 if $l =~ /^\| DL(\d+) \|/ && $1 > $max;
    }
}
my (%id, @ids);
my $next = $max + 1;
for my $label (@rows) {
    $id{$label} = $next;
    push @ids, $next++;
}

# The files rewritten: those the branch changed (against the merge base),
# new ones, and always the log and its row files.
my ($mb) = git("merge-base $base HEAD");
my %changed = map { $_ => 1 } git("diff --name-only $mb"),
    git('ls-files --others --exclude-standard');
$changed{$_} = 1 for @rowfiles, $log;
my %text;
for my $f (grep { $changed{$_} } @cand) {
    my $t = slurp($f);
    $t =~ s{$re}{'DL' . $id{ $1 // '' }}ge;
    $text{$f} = $t;
}
for my $f (@rowfiles, $log) {
    $text{$f} //= slurp($f);
}

# Each new row goes to the end of the file of its hundred, each index line
# to the end of its hundred's section (the last ones: the new ids are the
# highest).
my %new = map { $_ => 1 } @ids;
my (%row_text, %index_text);
for my $f (@rowfiles) {
    my @keep;
    for my $l (split /\n/, $text{$f}, -1) {
        if ($l =~ /^\| DL(\d+) \|/ && $new{$1}) { $row_text{$1} = $l; }
        else { push @keep, $l; }
    }
    $text{$f} = join("\n", @keep);
}
{
    my @keep;
    for my $l (split /\n/, $text{$log}, -1) {
        if ($l =~ /^\| DL(\d+) \|/ && $new{$1}) { $index_text{$1} = $l; }
        else { push @keep, $l; }
    }
    $text{$log} = join("\n", @keep);
}
my @created;
for my $n (@ids) {
    my $lo   = int($n / 100) * 100;
    my $hi   = $lo + 99;
    my $name = sprintf('dl-%03d-%03d.md', $lo, $hi);
    my $f    = "$dir/$name";
    if (!exists $text{$f}) {
        $text{$f} = "<!-- SPDX-License-Identifier: BSD-3-Clause -->\n"
            . "# Decision log, DL$lo to DL$hi\n\n"
            . "Rows in id order; the text of a row is never changed. The index, the\n"
            . "rules and the unused ids are in [`../decision-log.md`](../decision-log.md).\n\n"
            . "| Id | Decision | Not chosen | Why | Written in |\n"
            . "|---|---|---|---|---|\n";
        push @created, $f;
    }
    if (index($text{$log}, "## DL$lo to DL$hi:") < 0) {
        $text{$log} =~ s/\n*\z/\n/;
        $text{$log} .= "\n## DL$lo to DL$hi: [`decisions/$name`](decisions/$name)\n\n"
            . "| Id | Date | Who | Decision (start of the row) |\n"
            . "|---|---|---|---|\n";
    }
    $text{$f} =~ s/\n*\z/\n/;
    $text{$f} .= "$row_text{$n}\n";
    $text{$log} =~ s/\n*\z/\n/;
    $text{$log} .= "$index_text{$n}\n";
}
spew($_, $text{$_}) for sort keys %text;

my $left = 0;
for my $f (grep { -f $_ } git("grep -lI --untracked -F -e $tok")) {
    my $n = 0;
    for my $l (split /\n/, slurp($f)) {
        $n++;
        while ($l =~ /$re/g) {
            print STDERR "$f:$n: placeholder left\n";
            $left++;
        }
    }
}
for my $label (@rows) {
    printf "dl-assign: %s -> DL%d\n", $show->($label), $id{$label};
}
for my $f (@created) {
    print "dl-assign: new file $f: add it to the list at the top of $log\n";
}
if ($left) {
    print STDERR "dl-assign: $left placeholders left (in files the branch did not change?)\n";
    exit 1;
}
exit 0;
