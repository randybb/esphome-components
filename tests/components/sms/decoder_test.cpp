// g++ -std=c++20 -Wall -Wextra -fsanitize=address,undefined tests/components/sms/decoder_test.cpp -o /tmp/t && /tmp/t
#undef NDEBUG
#include "../../../components/sms/decoder.h"
#include <cassert>
#include <cstdio>
#include <cstdlib>
using namespace esphome::sms;

int main() {
  // SMS: the real part 2/2 from O2 (+CMT URC), then part 1 built the same way; joined in order
  Receiver sr;
  Sms sms;
  const std::string part2 = "+CMT: \"\",124\n0791249194099990640C912491944999940000622102901505407705000308020240C9393BEC2697"
                            "59203B88991EA3E965F79C1E56BBE7EB3A280CB2839C6FF97C5D07B9C36A72995E0689CB7A383B4C779741EE30E87E"
                            "BFBBDE32D77CFD82BFC9F0B73CFC92BFC3EDB4FBFC2287D9F374B995769BDFF276789C2EBB40D6F0BC0C7ACA00";
  assert(!sr.add(part2, 0, sms));
  assert(sr.add("0791249194099990640C912491944999940000622102901500402F050003080201AC697A584D2F83EC207D182D0FBBD3E3B40B94749BDFA037685C7687C768901D54ACB200", 1, sms));
  assert(sms.sender == "+421949949949" && sms.time == "2026-12-20T09:51:00+01:00");
  assert(sms.text == "Vitajte v zahranici. Info o cenach v EU, Islande, v Lichtenstajnsku a v Norsku najdete bezplatne na "
                     "www.o2.sk/podpora/roaming/dalsie-informacie. Vase O2");
  // A lost part, after the timeout
  assert(!sr.add(part2, 100, sms) && !sr.flush(15099, sms) && sr.flush(15100, sms));
  assert(sms.text.rfind(" [...]  Islande, v", 0) == 0 && sms.time == "2026-12-20T09:51:50+01:00");
  // Alphanumeric sender, UCS2 with a surrogate pair, no SC address
  assert(sr.add("00040AD04F1968BA0400086221122201008016017D006C007400FD0020006B00F401480020D83DDEA8", 0, sms) && sms.sender == "O2 SK" && sms.text == "Žltý kôň \U0001F6A8");
  assert(sms.time == "2026-12-21T22:10:00+02:00");
  // Garbage, a status report (MTI 2), cut PDUs
  assert(!sr.add("+CMT: \"\",5\n", 0, sms) && !sr.add("0006", 0, sms) && !sr.add("00020AD0", 0, sms));
  for (size_t n = 0; n < part2.size(); n++)
    sr.add(part2.substr(0, n), 0, sms);

  // Random PDUs must not read past their end
  srand(1);
  for (int n = 0; n < 200000; n++) {
    std::string hex;
    for (int k = rand() % 180; k > 0; k--)
      hex += "0123456789ABCDEF"[rand() % 16];
    sr.add(hex, n, sms);
    sr.flush(n, sms);
  }
  puts("ok");
}
