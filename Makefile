KVER ?= $(shell uname -r)
KDIR ?= /lib/modules/$(KVER)/build
PWD  := $(shell pwd)

# Kernel-safe x86_64 no_std target flags.
# -Z plt=yes turns external calls into R_X86_64_PLT32 instead of GOT-indirect
# calls, because the kernel module loader does not implement R_X86_64_GOTPCREL.
# core/compiler_builtins must be rebuilt with the same flags (-Z build-std),
# otherwise the precompiled sysroot core reintroduces GOT relocations.
RUST_TARGET ?= x86_64-unknown-none
RUSTFLAGS   ?= -C no-redzone=y -C code-model=kernel -C relocation-model=static -C jump-tables=no -Z plt=yes
RUSTC_BOOTSTRAP ?= 1

all: rust_lib
	$(MAKE) -C $(KDIR) M=$(PWD) modules

rust_lib:
	RUSTC_BOOTSTRAP=$(RUSTC_BOOTSTRAP) RUSTFLAGS="$(RUSTFLAGS)" \
		cargo build -Z build-std=core,compiler_builtins --release --target $(RUST_TARGET)
	cp target/$(RUST_TARGET)/release/librtl8821ce_rs.a $(PWD)/librtl8821ce_rs.a

clean:
	$(MAKE) -C $(KDIR) M=$(PWD) clean
	cargo clean
	rm -f $(PWD)/librtl8821ce_rs.a
