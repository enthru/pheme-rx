#pragma once
// Gowin .fs bitstream (text: lines of '0'/'1', comment lines start with '/') -> the
// bytes the configuration flash holds, as openFPGALoader writes them: every
// non-comment line, 8 characters per byte, MSB first, up to the first empty line.
// The header is checked on the way (IDCODE of the GW2A(R)-18, the 0x3B line ending it).
#include <stddef.h>
#include <stdint.h>

class FsImage {
public:
    // out: room for cap bytes
    FsImage(uint8_t *out, size_t cap) : out_(out), cap_(cap) {}
    // feed the file in pieces of any size; false once something is wrong (error())
    bool feed(const char *p, size_t n);
    // call after the last piece; false if the image is not complete or not for us
    bool finish();
    size_t size() const { return len_; }
    uint32_t idcode() const { return idcode_; }
    const char *error() const { return err_; }

    static constexpr uint32_t IDCODE_GW2A18 = 0x0000081B;

private:
    bool fail(const char *e) { if (!err_) err_ = e; return false; }
    bool endLine();

    uint8_t *out_;
    size_t cap_, len_ = 0;
    size_t line_start_ = 0;     // offset of the current line's first byte
    int bits_ = 0;              // bits of the current line
    uint8_t acc_ = 0;
    bool comment_ = false, at_start_ = true, ended_ = false, in_header_ = true, have_3b_ = false;
    uint32_t idcode_ = 0;
    const char *err_ = nullptr;
};
