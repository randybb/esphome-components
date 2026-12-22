#pragma once
// Decodes SMS-DELIVER PDUs (3GPP TS 23.040, a +CMT URC in PDU mode) into sender, time and UTF-8 text, and joins
// concatenated SMS. No ESPHome in here, see tests/components/sms/decoder_test.cpp.
#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <utility>
#include <vector>

namespace esphome::sms {

inline void put_utf8(std::string &out, uint32_t c) {
  if (c < 0x80) {
    out += char(c);
  } else if (c < 0x800) {
    out += char(0xC0 | c >> 6);
    out += char(0x80 | (c & 0x3F));
  } else if (c < 0x10000) {
    out += char(0xE0 | c >> 12);
    out += char(0x80 | (c >> 6 & 0x3F));
    out += char(0x80 | (c & 0x3F));
  } else {
    out += char(0xF0 | c >> 18);
    out += char(0x80 | (c >> 12 & 0x3F));
    out += char(0x80 | (c >> 6 & 0x3F));
    out += char(0x80 | (c & 0x3F));
  }
}

// TS 23.038 GSM 7 bit default alphabet with its extension table
// `count` septets at most (an SMS gives their number), from septet `skip` on
inline std::string decode_gsm7(const uint8_t *data, size_t len, size_t skip, size_t count = SIZE_MAX) {
  static const uint16_t BASE[128] = {
      '@',   0xA3,  '$',   0xA5,  0xE8,  0xE9,  0xF9,  0xEC,  0xF2,  0xC7,  '\n',  0xD8,  0xF8,  '\r',  0xC5,  0xE5,
      0x394, '_',   0x3A6, 0x393, 0x39B, 0x3A9, 0x3A0, 0x3A8, 0x3A3, 0x398, 0x39E, 0,     0xC6,  0xE6,  0xDF,  0xC9,
      ' ',   '!',   '"',   '#',   0xA4,  '%',   '&',   '\'',  '(',   ')',   '*',   '+',   ',',   '-',   '.',   '/',
      '0',   '1',   '2',   '3',   '4',   '5',   '6',   '7',   '8',   '9',   ':',   ';',   '<',   '=',   '>',   '?',
      0xA1,  'A',   'B',   'C',   'D',   'E',   'F',   'G',   'H',   'I',   'J',   'K',   'L',   'M',   'N',   'O',
      'P',   'Q',   'R',   'S',   'T',   'U',   'V',   'W',   'X',   'Y',   'Z',   0xC4,  0xD6,  0xD1,  0xDC,  0xA7,
      0xBF,  'a',   'b',   'c',   'd',   'e',   'f',   'g',   'h',   'i',   'j',   'k',   'l',   'm',   'n',   'o',
      'p',   'q',   'r',   's',   't',   'u',   'v',   'w',   'x',   'y',   'z',   0xE4,  0xF6,  0xF1,  0xFC,  0xE0};
  std::string out;
  bool escape = false;
  for (size_t i = skip; i < std::min(len * 8 / 7, count); i++) {
    size_t bit = i * 7;
    uint16_t w = data[bit / 8] | (bit / 8 + 1 < len ? data[bit / 8 + 1] << 8 : 0);
    uint8_t c = w >> bit % 8 & 0x7F;
    if (c == 0x1B) {
      escape = true;
      continue;
    }
    uint32_t u = BASE[c];
    if (escape) {
      switch (c) {
        case 0x14: u = '^'; break;
        case 0x28: u = '{'; break;
        case 0x29: u = '}'; break;
        case 0x2F: u = '\\'; break;
        case 0x3C: u = '['; break;
        case 0x3D: u = '~'; break;
        case 0x3E: u = ']'; break;
        case 0x40: u = '|'; break;
        case 0x65: u = 0x20AC; break;
        default: break;
      }
      escape = false;
    }
    if (u != '\r')  // the padding of a page
      put_utf8(out, u);
  }
  return out;
}

inline std::string decode_ucs2(const uint8_t *data, size_t len) {
  std::string out;
  for (size_t i = 0; i + 1 < len; i += 2) {
    uint32_t u = data[i] << 8 | data[i + 1];
    if (u >= 0xD800 && u < 0xDC00 && i + 3 < len) {
      uint32_t low = data[i + 2] << 8 | data[i + 3];
      if (low >= 0xDC00 && low < 0xE000) {
        u = 0x10000 + ((u - 0xD800) << 10) + (low - 0xDC00);
        i += 2;
      }
    }
    if (u != '\r' && u != 0)
      put_utf8(out, u);
  }
  return out;
}

// An SMS-DELIVER (TS 23.040), from a +CMT URC in PDU mode
struct Sms {
  std::string sender;  // "+421949949949", or the name an operator sends from
  std::string time;    // service centre time stamp, "2026-12-20T09:51:50+01:00"
  std::string text;    // " [...] " in place of a part that never came
};

class Receiver {
 public:
  explicit Receiver(uint32_t part_timeout_ms = 15000) : part_timeout_ms_(part_timeout_ms) {}

  // A +CMT URC with its PDU line, or the PDU line alone; true once `out` is complete (all its parts)
  bool add(const std::string &urc, uint32_t now, Sms &out) {
    size_t nl = urc.find('\n');
    std::vector<uint8_t> d;
    for (size_t i = nl == std::string::npos ? 0 : nl + 1;
         i + 1 < urc.size() && isxdigit(uint8_t(urc[i])) && isxdigit(uint8_t(urc[i + 1])); i += 2)
      d.push_back(strtoul(urc.substr(i, 2).c_str(), nullptr, 16));
    size_t i = d.empty() ? 1 : 1 + d[0];  // service centre address
    if (i + 2 > d.size() || (d[i] & 3) != 0)
      return false;  // not an SMS-DELIVER
    const bool udhi = d[i] & 0x40;
    const size_t digits = d[i + 1], oa = i + 3, oa_len = (digits + 1) / 2;
    i = oa + oa_len;
    if (i + 10 > d.size())
      return false;
    Sms sms;
    const uint8_t toa = d[oa - 1];
    if ((toa & 0x70) == 0x50) {  // alphanumeric, GSM 7 bit
      sms.sender = decode_gsm7(&d[oa], oa_len, 0, digits * 4 / 7);
    } else {
      if ((toa & 0x70) == 0x10)
        sms.sender = "+";
      for (size_t k = 0; k < digits; k++) {
        uint8_t n = k % 2 ? d[oa + k / 2] >> 4 : d[oa + k / 2] & 15;
        sms.sender += n < 10 ? char('0' + n) : "*#abc"[std::min<int>(n - 10, 4)];
      }
    }
    const uint8_t dcs = d[i + 1];
    const uint8_t *ts = d.data() + i + 2;
    auto bcd = [](uint8_t b) { return (b & 15) * 10 + (b >> 4); };
    const int quarters = bcd(ts[6] & 0xF7);
    char buf[48];
    snprintf(buf, sizeof(buf), "20%02d-%02d-%02dT%02d:%02d:%02d%c%02d:%02d", bcd(ts[0]), bcd(ts[1]), bcd(ts[2]),
             bcd(ts[3]), bcd(ts[4]), bcd(ts[5]), ts[6] & 8 ? '-' : '+', quarters / 4, quarters % 4 * 15);
    sms.time = buf;
    const size_t udl = d[i + 9];
    const uint8_t *ud = d.data() + i + 10;
    const size_t ud_bytes = d.size() - (i + 10);
    // Concatenated: the UDH holds the reference, the number of parts and this one's
    uint16_t ref = 0;
    uint8_t part = 1, total = 1;
    size_t header = 0;
    if (udhi && ud_bytes > 0) {
      header = ud[0] + 1;
      for (size_t h = 1; h + 1 < header && h + 1 < ud_bytes; h += 2 + ud[h + 1]) {
        const uint8_t iei = ud[h], len = ud[h + 1];
        if (iei == 0 && len == 3 && h + 4 < ud_bytes) {
          ref = ud[h + 2], total = ud[h + 3], part = ud[h + 4];
        } else if (iei == 8 && len == 4 && h + 5 < ud_bytes) {
          ref = ud[h + 2] << 8 | ud[h + 3], total = ud[h + 4], part = ud[h + 5];
        }
      }
      if (header > ud_bytes)
        return false;
    }
    // TS 23.038 SMS data coding: GSM 7 bit, 8 bit data or UCS2
    uint8_t charset = 0;
    if (dcs < 0x40) {
      charset = dcs >> 2 & 3;
    } else if ((dcs & 0xF0) == 0xF0) {
      charset = dcs >> 2 & 1;
    } else if ((dcs & 0xF0) == 0xE0) {
      charset = 2;
    }
    if (charset == 0) {
      sms.text = decode_gsm7(ud, ud_bytes, (header * 8 + 6) / 7, udl);
    } else if (charset == 2) {
      const size_t len = std::min(udl, ud_bytes);
      sms.text = len > header ? decode_ucs2(ud + header, len - header) : "";
    } else {
      sms.text = "(8 bit data)";
    }
    if (total <= 1 || part == 0 || part > total) {
      out = std::move(sms);
      return true;
    }
    size_t k = 0;
    while (k < this->pending_.size() && (this->pending_[k].ref != ref || this->pending_[k].sms.sender != sms.sender))
      k++;
    if (k == this->pending_.size())
      this->pending_.push_back({ref, now, sms, {}});
    Pending &p = this->pending_[k];
    if (p.parts.size() < total)
      p.parts.resize(total);
    p.last = now;
    if (part == 1)
      p.sms.time = sms.time;
    p.parts[part - 1] = {true, sms.text};
    for (auto &it : p.parts) {
      if (!it.first)
        return false;
    }
    return this->finish_(k, out);
  }

  // An SMS whose parts stopped coming; call it every few seconds until false
  bool flush(uint32_t now, Sms &out) {
    for (size_t k = 0; k < this->pending_.size(); k++) {
      if (now - this->pending_[k].last >= this->part_timeout_ms_)
        return this->finish_(k, out);
    }
    return false;
  }

 protected:
  struct Pending {
    uint16_t ref;
    uint32_t last;
    Sms sms;
    std::vector<std::pair<bool, std::string>> parts;
  };

  bool finish_(size_t k, Sms &out) {
    Pending p = std::move(this->pending_[k]);
    this->pending_.erase(this->pending_.begin() + k);
    out = std::move(p.sms);
    out.text.clear();
    for (auto &it : p.parts)
      out.text += it.first ? it.second : " [...] ";
    return true;
  }

  uint32_t part_timeout_ms_;
  std::vector<Pending> pending_;
};

}  // namespace esphome::sms
