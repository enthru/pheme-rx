#pragma once
struct Preferences {
    void begin(const char *, bool) {}
    void end() {}
    double getDouble(const char *, double d) { return d; }
    unsigned char getUChar(const char *, unsigned char d) { return d; }
    void putDouble(const char *, double) {}
    void putUChar(const char *, unsigned char) {}
    unsigned long getULong(const char *, unsigned long d) { return d; }
    void putULong(const char *, unsigned long) {}
    float getFloat(const char *, float d) { return d; }
    void putFloat(const char *, float) {}
    bool getBool(const char *, bool d) { return d; }
    void putBool(const char *, bool) {}
    size_t getBytesLength(const char *) { return 0; }
    size_t getBytes(const char *, void *, size_t) { return 0; }
    size_t putBytes(const char *, const void *, size_t n) { return n; }
    bool remove(const char *) { return true; }
};
