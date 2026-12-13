#include "qno_msgpack.hpp"

#include <bit>
#include <cstring>
#include <limits>

namespace {
    inline constexpr uint8_t MAX_NESTING_DEPTH = 16U;

    QNO::MsgPack::FrameStatus measureRecursive(std::span<const uint8_t> buf, size_t& pos, uint8_t depth) {
        using QNO::MsgPack::FrameStatus;

        if (depth > MAX_NESTING_DEPTH) return FrameStatus::INVALID;
        if (pos >= buf.size()) return FrameStatus::INCOMPLETE;

        const uint8_t tag = buf[pos++];

        auto need = [&](size_t n) -> bool {
            return (buf.size() - pos) >= n;
        };

        auto readBE16 = [&](uint16_t& out) -> bool {
            if (!need(2U)) return false;
            out = static_cast<uint16_t>((static_cast<uint16_t>(buf[pos]) << 8U) | buf[pos + 1U]);
            pos += 2U;
            return true;
        };

        auto readBE32 = [&](uint32_t& out) -> bool {
            if (!need(4U)) return false;
            out = (static_cast<uint32_t>(buf[pos]) << 24U) |
                  (static_cast<uint32_t>(buf[pos + 1U]) << 16U) |
                  (static_cast<uint32_t>(buf[pos + 2U]) << 8U) |
                  static_cast<uint32_t>(buf[pos + 3U]);
            pos += 4U;
            return true;
        };

        if (tag <= 0x7FU || tag >= 0xE0U) {
            return FrameStatus::COMPLETE;
        }

        if ((tag & 0xF0U) == 0x80U) {
            const uint32_t count = tag & 0x0FU;
            for (uint32_t i = 0; i < count; ++i) {
                auto st = measureRecursive(buf, pos, static_cast<uint8_t>(depth + 1U));
                if (st != FrameStatus::COMPLETE) return st;
                st = measureRecursive(buf, pos, static_cast<uint8_t>(depth + 1U));
                if (st != FrameStatus::COMPLETE) return st;
            }
            return FrameStatus::COMPLETE;
        }

        if ((tag & 0xF0U) == 0x90U) {
            const uint32_t count = tag & 0x0FU;
            for (uint32_t i = 0; i < count; ++i) {
                auto st = measureRecursive(buf, pos, static_cast<uint8_t>(depth + 1U));
                if (st != FrameStatus::COMPLETE) return st;
            }
            return FrameStatus::COMPLETE;
        }

        if ((tag & 0xE0U) == 0xA0U) {
            const size_t len = tag & 0x1FU;
            if (!need(len)) return FrameStatus::INCOMPLETE;
            pos += len;
            return FrameStatus::COMPLETE;
        }

        switch (tag) {
            case 0xC0U: //nil
            case 0xC2U: //false
            case 0xC3U: //true
                return FrameStatus::COMPLETE;

            case 0xC1U: //never used
                return FrameStatus::INVALID;

            case 0xC4U: //bin 8
            case 0xD9U: { //str 8
                if (!need(1U)) return FrameStatus::INCOMPLETE;
                const size_t len = buf[pos++];
                if (!need(len)) return FrameStatus::INCOMPLETE;
                pos += len;
                return FrameStatus::COMPLETE;
            }

            case 0xC5U: //bin 16
            case 0xDAU: { //str 16
                uint16_t len = 0;
                if (!readBE16(len)) return FrameStatus::INCOMPLETE;
                if (!need(len)) return FrameStatus::INCOMPLETE;
                pos += len;
                return FrameStatus::COMPLETE;
            }

            case 0xC6U: //bin 32
            case 0xDBU: { //str 32
                uint32_t len = 0;
                if (!readBE32(len)) return FrameStatus::INCOMPLETE;
                if (!need(len)) return FrameStatus::INCOMPLETE;
                pos += len;
                return FrameStatus::COMPLETE;
            }

            case 0xC7U: { //ext 8
                if (!need(2U)) return FrameStatus::INCOMPLETE;
                const size_t len = buf[pos];
                pos += 2U; //len + type
                if (!need(len)) return FrameStatus::INCOMPLETE;
                pos += len;
                return FrameStatus::COMPLETE;
            }

            case 0xC8U: { //ext 16
                uint16_t len = 0;
                if (!readBE16(len)) return FrameStatus::INCOMPLETE;
                if (!need(static_cast<size_t>(len) + 1U)) return FrameStatus::INCOMPLETE;
                pos += static_cast<size_t>(len) + 1U;
                return FrameStatus::COMPLETE;
            }

            case 0xC9U: { //ext 32
                uint32_t len = 0;
                if (!readBE32(len)) return FrameStatus::INCOMPLETE;
                if (!need(static_cast<size_t>(len) + 1U)) return FrameStatus::INCOMPLETE;
                pos += static_cast<size_t>(len) + 1U;
                return FrameStatus::COMPLETE;
            }

            case 0xCCU: //uint 8
            case 0xD0U: //int 8
                if (!need(1U)) return FrameStatus::INCOMPLETE;
                pos += 1U;
                return FrameStatus::COMPLETE;

            case 0xCDU: //uint 16
            case 0xD1U: //int 16
            case 0xD4U: //fixext 1 (type + 1)
                if (!need(2U)) return FrameStatus::INCOMPLETE;
                pos += 2U;
                return FrameStatus::COMPLETE;

            case 0xD5U: //fixext 2 (type + 2)
                if (!need(3U)) return FrameStatus::INCOMPLETE;
                pos += 3U;
                return FrameStatus::COMPLETE;

            case 0xCAU: //float 32
            case 0xCEU: //uint 32
            case 0xD2U: //int 32
                if (!need(4U)) return FrameStatus::INCOMPLETE;
                pos += 4U;
                return FrameStatus::COMPLETE;

            case 0xD6U: //fixext 4 (type + 4)
                if (!need(5U)) return FrameStatus::INCOMPLETE;
                pos += 5U;
                return FrameStatus::COMPLETE;

            case 0xCBU: //float 64
            case 0xCFU: //uint 64
            case 0xD3U: //int 64
                if (!need(8U)) return FrameStatus::INCOMPLETE;
                pos += 8U;
                return FrameStatus::COMPLETE;

            case 0xD7U: //fixext 8 (type + 8)
                if (!need(9U)) return FrameStatus::INCOMPLETE;
                pos += 9U;
                return FrameStatus::COMPLETE;

            case 0xD8U: //fixext 16 (type + 16)
                if (!need(17U)) return FrameStatus::INCOMPLETE;
                pos += 17U;
                return FrameStatus::COMPLETE;

            case 0xDCU: { //array 16
                uint16_t count = 0;
                if (!readBE16(count)) return FrameStatus::INCOMPLETE;
                for (uint32_t i = 0; i < count; ++i) {
                    auto st = measureRecursive(buf, pos, static_cast<uint8_t>(depth + 1U));
                    if (st != FrameStatus::COMPLETE) return st;
                }
                return FrameStatus::COMPLETE;
            }

            case 0xDDU: { //array 32
                uint32_t count = 0;
                if (!readBE32(count)) return FrameStatus::INCOMPLETE;
                for (uint32_t i = 0; i < count; ++i) {
                    auto st = measureRecursive(buf, pos, static_cast<uint8_t>(depth + 1U));
                    if (st != FrameStatus::COMPLETE) return st;
                }
                return FrameStatus::COMPLETE;
            }

            case 0xDEU: { //map 16
                uint16_t count = 0;
                if (!readBE16(count)) return FrameStatus::INCOMPLETE;
                for (uint32_t i = 0; i < count; ++i) {
                    auto st = measureRecursive(buf, pos, static_cast<uint8_t>(depth + 1U));
                    if (st != FrameStatus::COMPLETE) return st;
                    st = measureRecursive(buf, pos, static_cast<uint8_t>(depth + 1U));
                    if (st != FrameStatus::COMPLETE) return st;
                }
                return FrameStatus::COMPLETE;
            }

            case 0xDFU: { //map 32
                uint32_t count = 0;
                if (!readBE32(count)) return FrameStatus::INCOMPLETE;
                for (uint32_t i = 0; i < count; ++i) {
                    auto st = measureRecursive(buf, pos, static_cast<uint8_t>(depth + 1U));
                    if (st != FrameStatus::COMPLETE) return st;
                    st = measureRecursive(buf, pos, static_cast<uint8_t>(depth + 1U));
                    if (st != FrameStatus::COMPLETE) return st;
                }
                return FrameStatus::COMPLETE;
            }

            default:
                return FrameStatus::INVALID;
        }
    }
}

namespace QNO::MsgPack {
    FrameStatus measureFrame(std::span<const uint8_t> buf, size_t& out_len) {
        size_t pos = 0;
        const FrameStatus status = measureRecursive(buf, pos, 0U);
        out_len = (status == FrameStatus::COMPLETE) ? pos : 0U;
        return status;
    }

    Writer::Writer(std::span<uint8_t> buffer) : buf_(buffer) {}

    bool Writer::pushByte(uint8_t b) {
        if (failed_ || pos_ >= buf_.size()) {
            failed_ = true;
            return false;
        }
        buf_[pos_++] = b;
        return true;
    }

    bool Writer::pushBytes(const uint8_t* src, size_t len) {
        if (failed_ || len > (buf_.size() - pos_)) {
            failed_ = true;
            return false;
        }
        if (len > 0U) {
            std::memcpy(buf_.data() + pos_, src, len);
            pos_ += len;
        }
        return true;
    }

    bool Writer::pushBE16(uint16_t v) {
        const uint8_t bytes[2] = {
            static_cast<uint8_t>((v >> 8U) & 0xFFU),
            static_cast<uint8_t>(v & 0xFFU)
        };
        return pushBytes(bytes, 2U);
    }

    bool Writer::pushBE32(uint32_t v) {
        const uint8_t bytes[4] = {
            static_cast<uint8_t>((v >> 24U) & 0xFFU),
            static_cast<uint8_t>((v >> 16U) & 0xFFU),
            static_cast<uint8_t>((v >> 8U) & 0xFFU),
            static_cast<uint8_t>(v & 0xFFU)
        };
        return pushBytes(bytes, 4U);
    }

    bool Writer::pushBE64(uint64_t v) {
        const uint8_t bytes[8] = {
            static_cast<uint8_t>((v >> 56U) & 0xFFU),
            static_cast<uint8_t>((v >> 48U) & 0xFFU),
            static_cast<uint8_t>((v >> 40U) & 0xFFU),
            static_cast<uint8_t>((v >> 32U) & 0xFFU),
            static_cast<uint8_t>((v >> 24U) & 0xFFU),
            static_cast<uint8_t>((v >> 16U) & 0xFFU),
            static_cast<uint8_t>((v >> 8U) & 0xFFU),
            static_cast<uint8_t>(v & 0xFFU)
        };
        return pushBytes(bytes, 8U);
    }

    bool Writer::writeNil() { return pushByte(0xC0U); }
    bool Writer::writeBool(bool v) { return pushByte(v ? 0xC3U : 0xC2U); }

    bool Writer::writeUint(uint64_t v) {
        if (v <= 0x7FULL) return pushByte(static_cast<uint8_t>(v));
        if (v <= 0xFFULL) return pushByte(0xCCU) && pushByte(static_cast<uint8_t>(v));
        if (v <= 0xFFFFULL) return pushByte(0xCDU) && pushBE16(static_cast<uint16_t>(v));
        if (v <= 0xFFFFFFFFULL) return pushByte(0xCEU) && pushBE32(static_cast<uint32_t>(v));
        return pushByte(0xCFU) && pushBE64(v);
    }

    bool Writer::writeInt(int64_t v) {
        if (v >= 0) return writeUint(static_cast<uint64_t>(v));
        if (v >= -32) return pushByte(static_cast<uint8_t>(static_cast<int8_t>(v)));
        if (v >= -128) return pushByte(0xD0U) && pushByte(static_cast<uint8_t>(static_cast<int8_t>(v)));
        if (v >= -32768) return pushByte(0xD1U) && pushBE16(static_cast<uint16_t>(static_cast<int16_t>(v)));
        if (v >= std::numeric_limits<int32_t>::min()) {
            return pushByte(0xD2U) && pushBE32(static_cast<uint32_t>(static_cast<int32_t>(v)));
        }
        return pushByte(0xD3U) && pushBE64(static_cast<uint64_t>(v));
    }

    bool Writer::writeFloat(float v) {
        return pushByte(0xCAU) && pushBE32(std::bit_cast<uint32_t>(v));
    }

    bool Writer::writeDouble(double v) {
        return pushByte(0xCBU) && pushBE64(std::bit_cast<uint64_t>(v));
    }

    bool Writer::writeString(std::string_view s) {
        const size_t len = s.size();
        bool ok = false;
        if (len <= 31U) {
            ok = pushByte(static_cast<uint8_t>(0xA0U | len));
        } else if (len <= 0xFFU) {
            ok = pushByte(0xD9U) && pushByte(static_cast<uint8_t>(len));
        } else if (len <= 0xFFFFU) {
            ok = pushByte(0xDAU) && pushBE16(static_cast<uint16_t>(len));
        } else {
            ok = pushByte(0xDBU) && pushBE32(static_cast<uint32_t>(len));
        }
        return ok && pushBytes(reinterpret_cast<const uint8_t*>(s.data()), len);
    }

    bool Writer::writeBin(std::span<const uint8_t> data) {
        const size_t len = data.size();
        bool ok = false;
        if (len <= 0xFFU) {
            ok = pushByte(0xC4U) && pushByte(static_cast<uint8_t>(len));
        } else if (len <= 0xFFFFU) {
            ok = pushByte(0xC5U) && pushBE16(static_cast<uint16_t>(len));
        } else {
            ok = pushByte(0xC6U) && pushBE32(static_cast<uint32_t>(len));
        }
        return ok && pushBytes(data.data(), len);
    }

    bool Writer::writeArrayHeader(uint32_t count) {
        if (count <= 15U) return pushByte(static_cast<uint8_t>(0x90U | count));
        if (count <= 0xFFFFU) return pushByte(0xDCU) && pushBE16(static_cast<uint16_t>(count));
        return pushByte(0xDDU) && pushBE32(count);
    }

    bool Writer::writeMapHeader(uint32_t count) {
        if (count <= 15U) return pushByte(static_cast<uint8_t>(0x80U | count));
        if (count <= 0xFFFFU) return pushByte(0xDEU) && pushBE16(static_cast<uint16_t>(count));
        return pushByte(0xDFU) && pushBE32(count);
    }

    bool Writer::writeRaw(std::span<const uint8_t> raw_bytes) {
        return pushBytes(raw_bytes.data(), raw_bytes.size());
    }

    Reader::Reader(std::span<const uint8_t> buffer) : buf_(buffer) {}

    bool Reader::peekTag(uint8_t& tag) const {
        if (pos_ >= buf_.size()) return false;
        tag = buf_[pos_];
        return true;
    }

    bool Reader::isNil() const {
        return pos_ < buf_.size() && buf_[pos_] == 0xC0U;
    }

    bool Reader::popByte(uint8_t& b) {
        if (pos_ >= buf_.size()) return false;
        b = buf_[pos_++];
        return true;
    }

    bool Reader::popBE16(uint16_t& v) {
        if (remaining() < 2U) return false;
        v = static_cast<uint16_t>((static_cast<uint16_t>(buf_[pos_]) << 8U) | buf_[pos_ + 1U]);
        pos_ += 2U;
        return true;
    }

    bool Reader::popBE32(uint32_t& v) {
        if (remaining() < 4U) return false;
        v = (static_cast<uint32_t>(buf_[pos_]) << 24U) |
            (static_cast<uint32_t>(buf_[pos_ + 1U]) << 16U) |
            (static_cast<uint32_t>(buf_[pos_ + 2U]) << 8U) |
            static_cast<uint32_t>(buf_[pos_ + 3U]);
        pos_ += 4U;
        return true;
    }

    bool Reader::popBE64(uint64_t& v) {
        if (remaining() < 8U) return false;
        uint64_t acc = 0;
        for (size_t i = 0; i < 8U; ++i) {
            acc = (acc << 8U) | buf_[pos_ + i];
        }
        pos_ += 8U;
        v = acc;
        return true;
    }

    bool Reader::readNil() {
        uint8_t tag = 0;
        if (!peekTag(tag) || tag != 0xC0U) return false;
        ++pos_;
        return true;
    }

    bool Reader::readBool(bool& out) {
        uint8_t tag = 0;
        if (!peekTag(tag)) return false;
        if (tag == 0xC2U) {
            ++pos_;
            out = false;
            return true;
        }
        if (tag == 0xC3U) {
            ++pos_;
            out = true;
            return true;
        }
        return false;
    }

    bool Reader::readInt(int64_t& out) {
        uint8_t tag = 0;
        if (!peekTag(tag)) return false;

        if (tag <= 0x7FU) {
            ++pos_;
            out = static_cast<int64_t>(tag);
            return true;
        }
        if (tag >= 0xE0U) {
            ++pos_;
            out = static_cast<int64_t>(static_cast<int8_t>(tag));
            return true;
        }

        const size_t saved = pos_;
        ++pos_;
        switch (tag) {
            case 0xCCU: { uint8_t v = 0;  if (!popByte(v)) break; out = static_cast<int64_t>(v); return true; }
            case 0xCDU: { uint16_t v = 0; if (!popBE16(v)) break; out = static_cast<int64_t>(v); return true; }
            case 0xCEU: { uint32_t v = 0; if (!popBE32(v)) break; out = static_cast<int64_t>(v); return true; }
            case 0xCFU: {
                uint64_t v = 0;
                if (!popBE64(v) || v > static_cast<uint64_t>(std::numeric_limits<int64_t>::max())) break;
                out = static_cast<int64_t>(v);
                return true;
            }
            case 0xD0U: { uint8_t v = 0;  if (!popByte(v)) break; out = static_cast<int64_t>(static_cast<int8_t>(v)); return true; }
            case 0xD1U: { uint16_t v = 0; if (!popBE16(v)) break; out = static_cast<int64_t>(static_cast<int16_t>(v)); return true; }
            case 0xD2U: { uint32_t v = 0; if (!popBE32(v)) break; out = static_cast<int64_t>(static_cast<int32_t>(v)); return true; }
            case 0xD3U: { uint64_t v = 0; if (!popBE64(v)) break; out = static_cast<int64_t>(v); return true; }
            default: break;
        }
        pos_ = saved;
        return false;
    }

    bool Reader::readUint(uint64_t& out) {
        uint8_t tag = 0;
        if (!peekTag(tag)) return false;

        if (tag <= 0x7FU) {
            ++pos_;
            out = tag;
            return true;
        }

        const size_t saved = pos_;
        ++pos_;
        switch (tag) {
            case 0xCCU: { uint8_t v = 0;  if (!popByte(v)) break; out = v; return true; }
            case 0xCDU: { uint16_t v = 0; if (!popBE16(v)) break; out = v; return true; }
            case 0xCEU: { uint32_t v = 0; if (!popBE32(v)) break; out = v; return true; }
            case 0xCFU: { uint64_t v = 0; if (!popBE64(v)) break; out = v; return true; }
            case 0xD0U: {
                uint8_t v = 0;
                if (!popByte(v) || static_cast<int8_t>(v) < 0) break;
                out = static_cast<uint64_t>(static_cast<int8_t>(v));
                return true;
            }
            case 0xD1U: {
                uint16_t v = 0;
                if (!popBE16(v) || static_cast<int16_t>(v) < 0) break;
                out = static_cast<uint64_t>(static_cast<int16_t>(v));
                return true;
            }
            case 0xD2U: {
                uint32_t v = 0;
                if (!popBE32(v) || static_cast<int32_t>(v) < 0) break;
                out = static_cast<uint64_t>(static_cast<int32_t>(v));
                return true;
            }
            case 0xD3U: {
                uint64_t v = 0;
                if (!popBE64(v) || static_cast<int64_t>(v) < 0) break;
                out = v;
                return true;
            }
            default: break;
        }
        pos_ = saved;
        return false;
    }

    bool Reader::readFloat(float& out) {
        uint8_t tag = 0;
        if (!peekTag(tag)) return false;

        if (tag == 0xCAU) {
            const size_t saved = pos_;
            ++pos_;
            uint32_t bits = 0;
            if (!popBE32(bits)) {
                pos_ = saved;
                return false;
            }
            out = std::bit_cast<float>(bits);
            return true;
        }
        if (tag == 0xCBU) {
            double d = 0.0;
            if (!readDouble(d)) return false;
            out = static_cast<float>(d);
            return true;
        }
        int64_t iv = 0;
        if (readInt(iv)) {
            out = static_cast<float>(iv);
            return true;
        }
        return false;
    }

    bool Reader::readDouble(double& out) {
        uint8_t tag = 0;
        if (!peekTag(tag)) return false;

        if (tag == 0xCBU) {
            const size_t saved = pos_;
            ++pos_;
            uint64_t bits = 0;
            if (!popBE64(bits)) {
                pos_ = saved;
                return false;
            }
            out = std::bit_cast<double>(bits);
            return true;
        }
        if (tag == 0xCAU) {
            float f = 0.0f;
            if (!readFloat(f)) return false;
            out = static_cast<double>(f);
            return true;
        }
        int64_t iv = 0;
        if (readInt(iv)) {
            out = static_cast<double>(iv);
            return true;
        }
        return false;
    }

    bool Reader::readString(std::string_view& out) {
        uint8_t tag = 0;
        if (!peekTag(tag)) return false;

        const size_t saved = pos_;
        size_t len = 0;
        if ((tag & 0xE0U) == 0xA0U) {
            ++pos_;
            len = tag & 0x1FU;
        } else if (tag == 0xD9U) {
            ++pos_;
            uint8_t l = 0;
            if (!popByte(l)) { pos_ = saved; return false; }
            len = l;
        } else if (tag == 0xDAU) {
            ++pos_;
            uint16_t l = 0;
            if (!popBE16(l)) { pos_ = saved; return false; }
            len = l;
        } else if (tag == 0xDBU) {
            ++pos_;
            uint32_t l = 0;
            if (!popBE32(l)) { pos_ = saved; return false; }
            len = l;
        } else {
            return false;
        }

        if (remaining() < len) {
            pos_ = saved;
            return false;
        }

        out = std::string_view(reinterpret_cast<const char*>(buf_.data() + pos_), len);
        pos_ += len;
        return true;
    }

    bool Reader::readBin(std::span<const uint8_t>& out) {
        uint8_t tag = 0;
        if (!peekTag(tag)) return false;

        const size_t saved = pos_;
        size_t len = 0;
        if (tag == 0xC4U) {
            ++pos_;
            uint8_t l = 0;
            if (!popByte(l)) { pos_ = saved; return false; }
            len = l;
        } else if (tag == 0xC5U) {
            ++pos_;
            uint16_t l = 0;
            if (!popBE16(l)) { pos_ = saved; return false; }
            len = l;
        } else if (tag == 0xC6U) {
            ++pos_;
            uint32_t l = 0;
            if (!popBE32(l)) { pos_ = saved; return false; }
            len = l;
        } else {
            return false;
        }

        if (remaining() < len) {
            pos_ = saved;
            return false;
        }

        out = buf_.subspan(pos_, len);
        pos_ += len;
        return true;
    }

    bool Reader::readArrayHeader(uint32_t& count) {
        uint8_t tag = 0;
        if (!peekTag(tag)) return false;

        const size_t saved = pos_;
        if ((tag & 0xF0U) == 0x90U) {
            ++pos_;
            count = tag & 0x0FU;
            return true;
        }
        if (tag == 0xDCU) {
            ++pos_;
            uint16_t c = 0;
            if (!popBE16(c)) { pos_ = saved; return false; }
            count = c;
            return true;
        }
        if (tag == 0xDDU) {
            ++pos_;
            uint32_t c = 0;
            if (!popBE32(c)) { pos_ = saved; return false; }
            count = c;
            return true;
        }
        return false;
    }

    bool Reader::readMapHeader(uint32_t& count) {
        uint8_t tag = 0;
        if (!peekTag(tag)) return false;

        const size_t saved = pos_;
        if ((tag & 0xF0U) == 0x80U) {
            ++pos_;
            count = tag & 0x0FU;
            return true;
        }
        if (tag == 0xDEU) {
            ++pos_;
            uint16_t c = 0;
            if (!popBE16(c)) { pos_ = saved; return false; }
            count = c;
            return true;
        }
        if (tag == 0xDFU) {
            ++pos_;
            uint32_t c = 0;
            if (!popBE32(c)) { pos_ = saved; return false; }
            count = c;
            return true;
        }
        return false;
    }

    bool Reader::skipValue() {
        size_t len = 0;
        if (measureFrame(buf_.subspan(pos_), len) != FrameStatus::COMPLETE) {
            return false;
        }
        pos_ += len;
        return true;
    }

    bool Reader::readRawValue(std::span<const uint8_t>& out) {
        size_t len = 0;
        if (measureFrame(buf_.subspan(pos_), len) != FrameStatus::COMPLETE) {
            return false;
        }
        out = buf_.subspan(pos_, len);
        pos_ += len;
        return true;
    }
}
