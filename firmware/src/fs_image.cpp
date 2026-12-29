#include "fs_image.h"

bool FsImage::feed(const char *p, size_t n)
{
    if (err_) return false;
    for (size_t i = 0; i < n && !ended_; i++) {
        char c = p[i];
        if (c == '\r') continue;
        if (c == '\n') {
            if (comment_) comment_ = false;
            else if (at_start_) ended_ = true;      // empty line: end of the data
            else if (!endLine()) return false;
            at_start_ = true;
            continue;
        }
        if (comment_) continue;
        if (at_start_ && c == '/') { comment_ = true; at_start_ = false; continue; }
        at_start_ = false;
        if (c != '0' && c != '1') return fail("not a bitstream (.fs) file");
        acc_ = (acc_ << 1) | (c - '0');
        if ((++bits_ & 7) == 0) {
            if (len_ >= cap_) return fail("bitstream too large");
            out_[len_++] = acc_;
        }
    }
    return true;
}

bool FsImage::endLine()
{
    if (bits_ & 7) return fail("broken line in the .fs file");
    size_t nb = len_ - line_start_;
    if (in_header_ && nb > 0) {
        const uint8_t *l = out_ + line_start_;
        uint8_t key = l[0] & 0x7F;
        if (key == 0x06 && nb == 8)
            idcode_ = ((uint32_t)l[4] << 24) | ((uint32_t)l[5] << 16) | ((uint32_t)l[6] << 8) | l[7];
        if (key == 0x3B && nb == 4) { in_header_ = false; have_3b_ = true; }
    }
    line_start_ = len_;
    bits_ = 0;
    return true;
}

bool FsImage::finish()
{
    if (err_) return false;
    if (!at_start_ && !comment_ && !ended_ && !endLine()) return false;   // no newline at the end
    if (!have_3b_) return fail("bitstream header incomplete");
    if (idcode_ != IDCODE_GW2A18) return fail("bitstream is not for the GW2AR-18");
    if (len_ < 65536) return fail("bitstream too short");
    return true;
}
