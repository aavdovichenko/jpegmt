#include "JpegHuffmanEncoderTemplates.h"

namespace Jpeg
{

#if defined(PLATFORM_CPU_FEATURE_INT16x8)

static uint64_t reduce(Platform::Cpu::int16x8_t mask)
{
  Platform::Cpu::int64x2_t mask64x2{mask};
  uint64_t mask64 = (mask64x2 | mask64x2.shuffled<1, 1>()).get<0>();
  mask64 |= mask64 >> 32;
  return (mask64 | (mask64 >> 16)) & 0xffff;
}

typedef AcBitMask<Platform::Cpu::int16x8_t> AcBitMaskx8;

static inline AcBitMaskx8 acBitMaskx8_0() { return makeAcBitMask<Platform::Cpu::int16x8_t, 0, 1, 5, 6, 14, 15, 27, 28>(); };
static inline AcBitMaskx8 acBitMaskx8_1() { return makeAcBitMask<Platform::Cpu::int16x8_t, 2, 4, 7, 13, 16, 26, 29, 42>(); };
static inline AcBitMaskx8 acBitMaskx8_2() { return makeAcBitMask<Platform::Cpu::int16x8_t, 3, 8, 12, 17, 25, 30, 41, 43>(); };
static inline AcBitMaskx8 acBitMaskx8_3() { return makeAcBitMask<Platform::Cpu::int16x8_t, 9, 11, 18, 24, 31, 40, 44, 53>(); };
static inline AcBitMaskx8 acBitMaskx8_4() { return makeAcBitMask<Platform::Cpu::int16x8_t, 10, 19, 23, 32, 39, 45, 52, 54>(); };
static inline AcBitMaskx8 acBitMaskx8_5() { return makeAcBitMask<Platform::Cpu::int16x8_t, 20, 22, 33, 38, 46, 51, 55, 60>(); };
static inline AcBitMaskx8 acBitMaskx8_6() { return makeAcBitMask<Platform::Cpu::int16x8_t, 21, 34, 37, 47, 50, 56, 59, 61>(); };
static inline AcBitMaskx8 acBitMaskx8_7() { return makeAcBitMask<Platform::Cpu::int16x8_t, 35, 36, 48, 49, 57, 58, 62, 63>(); };

template<>
FORCE_INLINE uint64_t getAcMask<8>(const int16_t* block, int16_t* dst)
{
  using namespace Platform::Cpu;
  int16x8_t bits0_15 = int16x8_t::zero(), bits16_31 = int16x8_t::zero(), bits32_47 = int16x8_t::zero(), bits48_63 = int16x8_t::zero();
  int16x8_t w0 = int16x8_t::load<true>(block);
  int16x8_t w1 = int16x8_t::load<true>(block + 8);
  int16x8_t w2 = int16x8_t::load<true>(block + 16);
  int16x8_t w3 = int16x8_t::load<true>(block + 24);
  int16x8_t w4 = int16x8_t::load<true>(block + 32);
  int16x8_t w5 = int16x8_t::load<true>(block + 40);
  int16x8_t w6 = int16x8_t::load<true>(block + 48);
  int16x8_t w7 = int16x8_t::load<true>(block + 56);
  int16x8_t zero = int16x8_t::zero();

  updateMaskBits<int16x8_t, 0x3>(acBitMaskx8_0(), (w0 == zero).mask(), bits0_15, bits16_31, bits32_47, bits48_63);
  w0.onesComplement().store(dst);
  updateMaskBits<int16x8_t, 0x7>(acBitMaskx8_1(), (w1 == zero).mask(), bits0_15, bits16_31, bits32_47, bits48_63);
  w1.onesComplement().store(dst + 8);
  updateMaskBits<int16x8_t, 0x7>(acBitMaskx8_2(), (w2 == zero).mask(), bits0_15, bits16_31, bits32_47, bits48_63);
  w2.onesComplement().store(dst + 16);
  updateMaskBits<int16x8_t, 0xf>(acBitMaskx8_3(), (w3 == zero).mask(), bits0_15, bits16_31, bits32_47, bits48_63);
  w3.onesComplement().store(dst + 24);
  updateMaskBits<int16x8_t, 0xf>(acBitMaskx8_4(), (w4 == zero).mask(), bits0_15, bits16_31, bits32_47, bits48_63);
  w4.onesComplement().store(dst + 32);
  updateMaskBits<int16x8_t, 0xe>(acBitMaskx8_5(), (w5 == zero).mask(), bits0_15, bits16_31, bits32_47, bits48_63);
  w5.onesComplement().store(dst + 40);
  updateMaskBits<int16x8_t, 0xe>(acBitMaskx8_6(), (w6 == zero).mask(), bits0_15, bits16_31, bits32_47, bits48_63);
  w6.onesComplement().store(dst + 48);
  updateMaskBits<int16x8_t, 0xc>(acBitMaskx8_7(), (w7 == zero).mask(), bits0_15, bits16_31, bits32_47, bits48_63);
  w7.onesComplement().store(dst + 56);

  return reduce(bits0_15) | (reduce(bits16_31) << 16) | (reduce(bits32_47) << 32) | (reduce(bits48_63) << 48);
}

template <>
FORCE_INLINE static uint64_t extract8BitAc<16>(const int16_t* block, int8_t* ac8bit)
{
  typedef Platform::Cpu::SIMD<int16_t, 8> Simd16;
  typedef Platform::Cpu::SIMD<int8_t, 16> Simd8;

  Simd16::Type w0mask = Simd16::Type::create(0, (int16_t)0xffff, (int16_t)0xffff, (int16_t)0xffff, (int16_t)0xffff, (int16_t)0xffff, (int16_t)0xffff, (int16_t)0xffff);
  Simd16::Type w0 = Simd16::load(block) & w0mask, w1 = Simd16::load(block + 8), w2 = Simd16::load(block + 16), w3 = Simd16::load(block + 24);
  Simd16::Type w4 = Simd16::load(block + 32), w5 = Simd16::load(block + 40), w6 = Simd16::load(block + 48), w7 = Simd16::load(block + 56);
  bool all8bit = (((Simd16::abs(w0) | Simd16::abs(w1) | Simd16::abs(w2) | Simd16::abs(w3) | Simd16::abs(w4) | Simd16::abs(w5) | Simd16::abs(w6) | Simd16::abs(w7)) & 
    Simd16::populate((int16_t)0xff80)) == Simd16::zero()).allTrue();
  if (!all8bit)
    return 0xffffffffffffffffull;

  Simd8::Type t0 = Simd16::create4BitKeyInt8LookupTable(w0.onesComplement(), w1.onesComplement()), t1 = Simd16::create4BitKeyInt8LookupTable(w2.onesComplement(), w3.onesComplement());
  Simd8::Type t2 = Simd16::create4BitKeyInt8LookupTable(w4.onesComplement(), w5.onesComplement()), t3 = Simd16::create4BitKeyInt8LookupTable(w6.onesComplement(), w7.onesComplement());

  uint64_t mask0 = lookup8BitAc<16, 0x7>(Simd8::Type::create(1, 8, 16, 9, 2, 3, 10, 17, 24, 32, 25, 18, 11, 4, 5, 12), t0, t1, t2, t3, ac8bit);
  uint64_t mask1 = lookup8BitAc<16>(Simd8::Type::create(19, 26, 33, 40, 48, 41, 34, 27, 20, 13, 6, 7, 14, 21, 28, 35), t0, t1, t2, t3, ac8bit + 16);
  uint64_t mask2 = lookup8BitAc<16>(Simd8::Type::create(42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23, 30, 37, 44, 51, 58), t0, t1, t2, t3, ac8bit + 32);
  uint64_t mask3 = lookup8BitAc<16, 0xe>(Simd8::Type::create(59, 52, 45, 38, 31, 39, 46, 53, 60, 61, 54, 47, 55, 62, 63, 0), t0, t1, t2, t3, ac8bit + 48);

  return ~(mask0 | (mask1 << 16) | (mask2 << 32) | (mask3 << 48));
}

FORCE_INLINE static Platform::Cpu::SIMD<int8_t, 16>::Type lookupAcValues(Platform::Cpu::SIMD<int8_t, 16>::Type indices, Platform::Cpu::SIMD<int8_t, 16>::Type ac,
  Platform::Cpu::SIMD<int8_t, 16>::Type highBits)
{
  typedef Platform::Cpu::SIMD<int8_t, 16> Simd;
  return Simd::lookup4BitKeyValues(indices, ac) & ((indices & Simd::populate((int8_t)0xf0)) == highBits).mask();;
}

template <>
FORCE_INLINE static Platform::Cpu::SIMD<int8_t, 16>::Type lookupAcValues<16, 0>(Platform::Cpu::SIMD<int8_t, 16>::Type indices, Platform::Cpu::SIMD<int8_t, 16>::Type ac)
{
  return lookupAcValues(indices, ac, Platform::Cpu::SIMD<int8_t, 16>::zero());
}

template <>
FORCE_INLINE static Platform::Cpu::SIMD<int8_t, 16>::Type lookupAcValues<16, 1>(Platform::Cpu::SIMD<int8_t, 16>::Type indices, Platform::Cpu::SIMD<int8_t, 16>::Type ac)
{
  return lookupAcValues(indices, ac, Platform::Cpu::SIMD<int8_t, 16>::populate(0x10));
}

template <>
FORCE_INLINE static Platform::Cpu::SIMD<int8_t, 16>::Type lookupAcValues<16, 2>(Platform::Cpu::SIMD<int8_t, 16>::Type indices, Platform::Cpu::SIMD<int8_t, 16>::Type ac)
{
  return lookupAcValues(indices, ac, Platform::Cpu::SIMD<int8_t, 16>::populate(0x20));
}

template <>
FORCE_INLINE static Platform::Cpu::SIMD<int8_t, 16>::Type lookupAcValues<16, 3>(Platform::Cpu::SIMD<int8_t, 16>::Type indices, Platform::Cpu::SIMD<int8_t, 16>::Type ac)
{
  return lookupAcValues(indices, ac, Platform::Cpu::SIMD<int8_t, 16>::populate(0x30));
}

FORCE_INLINE static Platform::Cpu::SIMD<int8_t, 16>::Type lookupAcBitsAndMask(Platform::Cpu::SIMD<int8_t, 16>::Type indices,
  Platform::Cpu::SIMD<int8_t, 16>::Type ac0, Platform::Cpu::SIMD<int8_t, 16>::Type ac1,
  Platform::Cpu::SIMD<int8_t, 16>::Type& aci, Platform::Cpu::SIMD<int8_t, 16>::Type& mask)
{
  typedef Platform::Cpu::SIMD<int8_t, 16> Simd;

  Simd::Type highBitMask = Simd::populate((int8_t)0xf0);
  Simd::Type highBits = indices & highBitMask;

  aci = Simd::lookup4BitKeyValues(indices, ac0) & (highBits == Simd::zero()).mask();
  aci |= Simd::lookup4BitKeyValues(indices, ac1) & (highBits == Simd::populate(0x10)).mask();
  return lookupAcBitsAndMask<16>(aci, mask, highBitMask);
}

static Platform::Cpu::SIMD<int8_t, 16>::Type lookupAcBitsAndMask(Platform::Cpu::SIMD<int8_t, 16>::Type indices,
  Platform::Cpu::SIMD<int8_t, 16>::Type ac0, Platform::Cpu::SIMD<int8_t, 16>::Type ac1, int8_t* maskedac)
{
  Platform::Cpu::SIMD<int8_t, 16>::Type aci, mask, bits = lookupAcBitsAndMask(indices, ac0, ac1, aci, mask);
  (aci & mask).store(maskedac);
  return bits;
}

FORCE_INLINE static bool lookupAcHuffmanCodeSizes(const HuffmanEncoder::LookupTable& table, 
  const Platform::Cpu::SIMD<int8_t, 16>::Type* bits, const Platform::Cpu::SIMD<int8_t, 16>::NativeType* zeroes, int8_t* codeSizes)
{
  typedef Platform::Cpu::SIMD<int8_t, 16> Simd;
  Simd::Type indexZeroes0 = Simd::Type{zeroes[0]} &(Simd::Type{zeroes[0]} > Simd::populate(-1)).mask() & Simd::populate(0xf);
  Simd::Type indexZeroes1 = Simd::Type{zeroes[1]} &(Simd::Type{zeroes[1]} > Simd::populate(-1)).mask() & Simd::populate(0xf);

  if ((bits[0] < Simd::populate(4)).allTrue() && (bits[1] < Simd::populate(4)).allTrue())
  {
    Simd::NativeType codeIndices[2] = {bits[0] | (indexZeroes0 << 2), bits[1] | (indexZeroes1 << 2)};
    return lookupAcHuffmanCodeSizes<16, 2, 6>(codeIndices, table.m_lowQCodeSize, codeSizes);
  }

  Simd::NativeType codeIndices[2] = {bits[0] | (indexZeroes0 << 3), bits[1] | (indexZeroes1 << 3)};
  if ((indexZeroes0 < Simd::populate(8)).allTrue() && (indexZeroes1 < Simd::populate(8)).allTrue())
    return lookupAcHuffmanCodeSizes<16, 2, 6>(codeIndices, table.m_highQCodeSize, codeSizes);
  else
    return lookupAcHuffmanCodeSizes<16, 2, 7>(codeIndices, table.m_highQCodeSize, codeSizes);
}

FORCE_INLINE static int lookupAcHuffmanCodes(const HuffmanEncoder::LookupTable& table,
  const Platform::Cpu::SIMD<int8_t, 16>::Type* aci, const Platform::Cpu::SIMD<int8_t, 16>::Type* bits, 
  const Platform::Cpu::SIMD<int8_t, 16>::Type* mask, const Platform::Cpu::SIMD<int8_t, 16>::NativeType* zeroes,
  int8_t* codeSizes, uint8_t* codes8bit, uint16_t* codes16bit, uint32_t* codes32bit, int8_t* codeIndices, int8_t* maskedac)
{
  typedef Platform::Cpu::SIMD<int8_t, 16> Simd;
  Simd::NativeType ac[2] = {aci[0] & mask[0], aci[1] & mask[1]};
  Simd::Type indexZeroes0 = Simd::Type{zeroes[0]} & (Simd::Type{zeroes[0]} > Simd::populate(-1)).mask() & Simd::populate(0xf);
  Simd::Type indexZeroes1 = Simd::Type{zeroes[1]} & (Simd::Type{zeroes[1]} > Simd::populate(-1)).mask() & Simd::populate(0xf);

  if ((bits[0] < Simd::populate(4)).allTrue() && (bits[1] < Simd::populate(4)).allTrue())
  {
    Simd::NativeType codeIndices[2] = {bits[0] | (indexZeroes0 << 2), bits[1] | (indexZeroes1 << 2)};
    return lookupAcHuffmanCodes<16, 2>(codeIndices, ac, table.m_lowQCodeSize, table.m_lowQCode, codeSizes, codes8bit, codes16bit, codes32bit);
  }
  if ((indexZeroes0 < Simd::populate(8)).allTrue() && (indexZeroes1 < Simd::populate(8)).allTrue())
  {
    Simd::NativeType codeIndices[2] = {bits[0] | (indexZeroes0 << 3), bits[1] | (indexZeroes1 << 3)};
    return lookupAcHuffmanCodes<16, 2>(codeIndices, ac, table.m_highQCodeSize, table.m_highQCode, codeSizes, codes8bit, codes16bit, codes32bit);
  }

  Simd::store(maskedac, ac[0]);
  Simd::store(maskedac + 16, ac[1]);
  (bits[0] | (Simd::Type{zeroes[0]} << 4)).store(codeIndices);
  (bits[1] | (Simd::Type{zeroes[1]} << 4)).store(codeIndices + 16);
  return 0;
}

template <>
bool lookupAcHuffmanCodeSizes<16>(const HuffmanEncoder::LookupTable& table,
  const Platform::Cpu::SIMD<int8_t, 16>::NativeType* indices, const int8_t* ac01,
  const Platform::Cpu::SIMD<int8_t, 16>::NativeType* zeroes,
  int8_t* codeSizes, int8_t* codeIndices, int8_t* maskedac)
{
  typedef Platform::Cpu::SIMD<int8_t, 16> Simd;

  Simd::Type ac0 = Simd::load(ac01), ac1 = Simd::load(ac01 + 16);
  Simd::Type aci[2], mask[2], bits[2];
  bits[0] = lookupAcBitsAndMask(indices[0], ac0, ac1, aci[0], mask[0]);
  bits[1] = lookupAcBitsAndMask(indices[1], ac0, ac1, aci[1], mask[1]);

  Simd::store(maskedac, aci[0] & mask[0]);
  Simd::store(maskedac + 16, aci[1] & mask[1]);
  (bits[0] | (Simd::Type{zeroes[0]} << 4)).store(codeIndices);
  (bits[1] | (Simd::Type{zeroes[1]} << 4)).store(codeIndices + 16);
  return lookupAcHuffmanCodeSizes(table, bits, zeroes, codeSizes);
}

template <>
int lookupAcHuffmanCodes<16>(const HuffmanEncoder::LookupTable& table,
  const Platform::Cpu::SIMD<int8_t, 16>::NativeType* indices, const int8_t* ac01,
  const Platform::Cpu::SIMD<int8_t, 16>::NativeType* zeroes,
  int8_t* codeSizes, uint8_t* codes8bit, uint16_t* codes16bit, uint32_t* codes32bit,
  int8_t* codeIndices, int8_t* maskedac)
{
  typedef Platform::Cpu::SIMD<int8_t, 16> Simd;

  Simd::Type ac0 = Simd::load(ac01), ac1 = Simd::load(ac01 + 16);
  Simd::Type aci[2], mask[2], bits[2];
  bits[0] = lookupAcBitsAndMask(indices[0], ac0, ac1, aci[0], mask[0]);
  bits[1] = lookupAcBitsAndMask(indices[1], ac0, ac1, aci[1], mask[1]);
  return lookupAcHuffmanCodes(table, aci, bits, mask, zeroes, codeSizes, codes8bit, codes16bit, codes32bit, codeIndices, maskedac);
}

FORCE_INLINE static void lookupLowAcBitsAndMask(const Platform::Cpu::SIMD<int8_t, 16>::NativeType* indices,
  Platform::Cpu::SIMD<int8_t, 16>::Type ac0, Platform::Cpu::SIMD<int8_t, 16>::Type ac1,
  Platform::Cpu::SIMD<int8_t, 16>::Type ac2, Platform::Cpu::SIMD<int8_t, 16>::Type ac3,
  Platform::Cpu::SIMD<int8_t, 16>::Type* aci, Platform::Cpu::SIMD<int8_t, 16>::Type* bits, Platform::Cpu::SIMD<int8_t, 16>::Type* mask)
{
  typedef Platform::Cpu::SIMD<int8_t, 16> Simd;

  Simd::Type highBitMask = Simd::populate((int8_t)0xf0);
  for (int i = 0; i < 2; i++)
  {
    Simd::Type highBits = Simd::Type{indices[i]} &highBitMask;
    aci[i] = Simd::lookup4BitKeyValues(indices[i], ac0) & (highBits == Simd::zero()).mask();
    aci[i] |= Simd::lookup4BitKeyValues(indices[i], ac1) & (highBits == Simd::populate(0x10)).mask();
//    if (!(highBits < Simd::populate(0x20)).allTrue())
    {
      aci[i] |= Simd::lookup4BitKeyValues(indices[i], ac2) & (highBits == Simd::populate(0x20)).mask();
      aci[i] |= Simd::lookup4BitKeyValues(indices[i], ac3) & (highBits == Simd::populate(0x30)).mask();
    }
    bits[i] = lookupAcBitsAndMask<16>(aci[i], mask[i], highBitMask);
  }
}

template <>
int lookupLowAcHuffmanCodes<16>(const HuffmanEncoder::LookupTable& table,
  const Platform::Cpu::SIMD<int8_t, 16>::NativeType* indices, const int8_t* ac, const Platform::Cpu::SIMD<int8_t, 16>::NativeType* zeroes,
  int8_t* codeSizes, uint8_t* codes8bit, uint16_t* codes16bit, uint32_t* codes32bit, int8_t* codeIndices, int8_t* maskedac)
{
  typedef Platform::Cpu::SIMD<int8_t, 16> Simd;

  Simd::Type aci[2], bits[2], mask[2];
  lookupLowAcBitsAndMask(indices, Simd::load(ac), Simd::load(ac + 16), Simd::load(ac + 32), Simd::load(ac + 48), aci, bits, mask);
  return lookupAcHuffmanCodes(table, aci, bits, mask, zeroes, codeSizes, codes8bit, codes16bit, codes32bit, codeIndices, maskedac);
}

template <>
int64_t HuffmanEncoder::encodeBlocksImplementation<8, HuffmanEncoder::Low>(const int16_t* block, const int* mcuComponents, int mcuBlockCount,
  const HuffmanEncoder* componentEncoders, const int* componentEncoderIndices, int* componentDc, int mcuCount,
  uint64_t* output, int64_t outputOffset, int64_t outputSizeInItems)
{
  return encodeBlocks<8, Low>(block, mcuComponents, mcuBlockCount, componentEncoders, componentEncoderIndices, componentDc, mcuCount, output, outputOffset, outputSizeInItems);
}

template <>
int64_t HuffmanEncoder::encodeBlocksImplementation<8, HuffmanEncoder::Medium>(const int16_t* block, const int* mcuComponents, int mcuBlockCount,
  const HuffmanEncoder* componentEncoders, const int* componentEncoderIndices, int* componentDc, int mcuCount,
  uint64_t* output, int64_t outputOffset, int64_t outputSizeInItems)
{
  return encodeBlocks<8, Medium>(block, mcuComponents, mcuBlockCount, componentEncoders, componentEncoderIndices, componentDc, mcuCount, output, outputOffset, outputSizeInItems);
}

template <>
int64_t HuffmanEncoder::encodeBlocksImplementation<8, HuffmanEncoder::High>(const int16_t* block, const int* mcuComponents, int mcuBlockCount,
  const HuffmanEncoder* componentEncoders, const int* componentEncoderIndices, int* componentDc, int mcuCount,
  uint64_t* output, int64_t outputOffset, int64_t outputSizeInItems)
{
  return encodeBlocks<8, High>(block, mcuComponents, mcuBlockCount, componentEncoders, componentEncoderIndices, componentDc, mcuCount, output, outputOffset, outputSizeInItems);
}

#else // defined(PLATFORM_CPU_FEATURE_INT16x16)

template <>
int64_t HuffmanEncoder::encodeBlocksImplementation<8, HuffmanEncoder::Low>(const int16_t*, const int*, int, const HuffmanEncoder*, const int*, int*, int, uint64_t*, int64_t, int64_t)
{
  assert(false);
  return 0;
}

template <>
int64_t HuffmanEncoder::encodeBlocksImplementation<8, HuffmanEncoder::Medium>(const int16_t*, const int*, int, const HuffmanEncoder*, const int*, int*, int, uint64_t*, int64_t, int64_t)
{
  assert(false);
  return 0;
}

template <>
int64_t HuffmanEncoder::encodeBlocksImplementation<8, HuffmanEncoder::High>(const int16_t*, const int*, int, const HuffmanEncoder*, const int*, int*, int, uint64_t*, int64_t, int64_t)
{
  assert(false);
  return 0;
}

template <>
static uint64_t extract8BitAc<16>(const int16_t*, int8_t*)
{
  return 0xffffffffffffffffull;
}

template<> static void lookupAcCodeIndices<16>(const Platform::Cpu::SIMD<int8_t, 16>::NativeType*, const int8_t*, const Platform::Cpu::SIMD<int8_t, 16>::NativeType*, int8_t*, int8_t*) {}
template<> static void lookupAcCodeLowIndices<16>(const Platform::Cpu::SIMD<int8_t, 16>::NativeType*, const int8_t*, const Platform::Cpu::SIMD<int8_t, 16>::NativeType*, int8_t*, int8_t*) {}
template<> static void lookupAcCodeHighIndices<16>(const Platform::Cpu::SIMD<int8_t, 16>::NativeType*, const int8_t*, const Platform::Cpu::SIMD<int8_t, 16>::NativeType*, int8_t*, int8_t*) {}

#endif // defined(PLATFORM_CPU_FEATURE_INT16x16)

}
