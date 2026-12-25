#ifndef UART_FRAME_H
#define UART_FRAME_H
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>
/* CRC-16/CCITT-FALSE: polynomial 0x1021, initial 0xffff, no reflection. */
static inline uint16_t uart_crc(const char *s, size_t n)
{
  uint16_t crc = 0xffff; // Khởi tạo thanh ghi CRC với giá trị 0xFFFF

  while (n--) { // Duyệt lần lượt từng byte của chuỗi dữ liệu
    // *s++: Lấy ký tự hiện tại rồi chuyển con trỏ sang ký tự tiếp theo
    // (unsigned char): Đảm bảo giá trị byte không âm
    // (uint16_t): Chuyển giá trị sang kiểu 16 bit
    // << 8: Dịch trái 8 bit để đưa byte vào 8 bit cao
    // ^=: Thực hiện phép XOR với giá trị CRC hiện tại
    crc ^= (uint16_t)(unsigned char)*s++ << 8;

    // Mỗi byte gồm 8 bit nên cần xử lý 8 lần
    for (unsigned i = 0; i < 8; ++i)
      // crc & 0x8000: Kiểm tra bit cao nhất của CRC (bit 15)
      //
      // Nếu bit cao nhất bằng 1:
      //   Dịch trái 1 bit rồi XOR với đa thức 0x1021
      //
      // Nếu bit cao nhất bằng 0:
      //   Chỉ dịch trái 1 bit
      //
      // Ép kiểu uint16_t để giữ lại 16 bit thấp của kết quả
      crc = (uint16_t)((crc & 0x8000) ? (crc << 1) ^ 0x1021 : crc << 1);
  }
  return crc; // Trả về mã CRC-16 sau khi xử lý toàn bộ dữ liệu
}
static inline int uart_frame_encode(char *out, size_t capacity, const char *body)
{
  int n = snprintf(out, capacity, "$%s*%04X\r\n", body,
                   (unsigned)uart_crc(body, strlen(body)));
  return n > 0 && (size_t)n < capacity ? n : 0;
}
/* In-place decode. Strict length and uppercase hex avoid accepting trailing junk. */
static inline int uart_frame_decode(char *frame)
{
  if (frame[0] != '$') return 0;
  char *star = strchr(frame + 1, '*');
  if (!star || strlen(star + 1) != 4) return 0;
  unsigned expected = 0;
  for (int i = 1; i <= 4; ++i) {
    char c = star[i];
    if (!((c >= '0' && c <= '9') || (c >= 'A' && c <= 'F'))) return 0;
    expected = expected * 16 + (unsigned)(c <= '9' ? c - '0' : c - 'A' + 10);
  }
  if (uart_crc(frame + 1, (size_t)(star - frame - 1)) != expected) return 0;
  *star = 0;
  memmove(frame, frame + 1, (size_t)(star - frame));
  return 1;
}
#endif
