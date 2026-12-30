#!/bin/sh
# Build the isolated fork with an audited sibling checkout. Never replace a user's checkout.
set -eu
cd "$(dirname "$0")/.."
rev=042324b8cb6d708f43e688d84640e8bab8c2b7c7
src=../SolidCraftTrivariate
if ! test -e "$src"; then
    git init -q "$src"
    git -C "$src" remote add origin https://github.com/jeffwitz/SolidCraftTrivariate.git
    git -C "$src" fetch --depth 1 origin "$rev"
    git -C "$src" checkout --detach "$rev"
fi
if ! test "$(git -C "$src" rev-parse HEAD)" = "$rev" || test -n "$(git -C "$src" status --porcelain -- Cargo.toml src tools/column-elasticity)"; then
    echo "Expected a clean sibling checkout at $rev. Use a fresh parent directory." >&2
    exit 1
fi
exec cargo build --locked -p fieldcraft -p fieldcraft-cli "$@"
