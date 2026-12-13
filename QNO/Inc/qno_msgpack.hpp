#pragma once

#include <concepts>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>

namespace QNO::MsgPack {
    //checking whether a complete MessagePack value is present in a byte stream
    enum class FrameStatus : uint8_t {
        COMPLETE,   //a full MessagePack value is available
        INCOMPLETE, //valid prefix, wait for more bytes from UART
        INVALID     //malformed/corrupted tag or nesting too deep
    };

    //inspects a byte stream and computes the byte length of the first complete MessagePack value
    FrameStatus measureFrame(std::span<const uint8_t> buf, size_t& out_len);

    //MessagePack encoder writing into a caller supplied buffer
    class Writer {
    public:
        explicit Writer(std::span<uint8_t> buffer);

        bool writeNil();
        bool writeBool(bool v);
        bool writeInt(int64_t v);
        bool writeUint(uint64_t v);
        bool writeFloat(float v);
        bool writeDouble(double v);
        bool writeString(std::string_view s);
        bool writeBin(std::span<const uint8_t> data);
        bool writeArrayHeader(uint32_t count);
        bool writeMapHeader(uint32_t count);
        bool writeRaw(std::span<const uint8_t> raw_bytes);

        //generic typed write overloads for template callers
        bool write(bool v) { return writeBool(v); }
        bool write(float v) { return writeFloat(v); }
        bool write(double v) { return writeDouble(v); }
        bool write(const char* s) { return writeString(s != nullptr ? std::string_view(s) : std::string_view{}); }
        bool write(std::string_view s) { return writeString(s); }
        bool write(std::span<const uint8_t> b) { return writeBin(b); }

        template <std::signed_integral T>
        bool write(T v) { return writeInt(static_cast<int64_t>(v)); }

        template <std::unsigned_integral T>
            requires (!std::same_as<T, bool>)
        bool write(T v) { return writeUint(static_cast<uint64_t>(v)); }

        std::span<const uint8_t> written() const { return buf_.subspan(0, pos_); }
        size_t size() const { return pos_; }
        bool ok() const { return !failed_; }

    private:
        bool pushByte(uint8_t b);
        bool pushBytes(const uint8_t* src, size_t len);
        bool pushBE16(uint16_t v);
        bool pushBE32(uint32_t v);
        bool pushBE64(uint64_t v);

        std::span<uint8_t> buf_;
        size_t pos_ = 0;
        bool failed_ = false;
    };

    //MessagePack decoder reading sequentially from a byte buffer
    class Reader {
    public:
        explicit Reader(std::span<const uint8_t> buffer);

        bool peekTag(uint8_t& tag) const;
        bool isNil() const;

        bool readNil();
        bool readBool(bool& out);
        bool readInt(int64_t& out);
        bool readUint(uint64_t& out);
        bool readFloat(float& out);
        bool readDouble(double& out);
        bool readString(std::string_view& out);
        bool readBin(std::span<const uint8_t>& out);
        bool readArrayHeader(uint32_t& count);
        bool readMapHeader(uint32_t& count);

        bool skipValue();
        bool readRawValue(std::span<const uint8_t>& out);

        //generic typed read overloads for template callers
        bool read(bool& out) { return readBool(out); }
        bool read(float& out) { return readFloat(out); }
        bool read(double& out) { return readDouble(out); }
        bool read(std::string_view& out) { return readString(out); }
        bool read(std::span<const uint8_t>& out) { return readBin(out); }

        template <std::signed_integral T>
        bool read(T& out) {
            int64_t tmp = 0;
            if (!readInt(tmp)) return false;
            out = static_cast<T>(tmp);
            return true;
        }

        template <std::unsigned_integral T>
            requires (!std::same_as<T, bool>)
        bool read(T& out) {
            uint64_t tmp = 0;
            if (!readUint(tmp)) return false;
            out = static_cast<T>(tmp);
            return true;
        }

        size_t position() const { return pos_; }
        size_t remaining() const { return buf_.size() - pos_; }

    private:
        bool popByte(uint8_t& b);
        bool popBE16(uint16_t& v);
        bool popBE32(uint32_t& v);
        bool popBE64(uint64_t& v);

        std::span<const uint8_t> buf_;
        size_t pos_ = 0;
    };
}
