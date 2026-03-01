#include "JpegHuffmanEncoderTemplates.h"

namespace Jpeg
{
#if defined(PLATFORM_CPU_FEATURE_INT16x16)

static uint64_t reduce(Platform::Cpu::int16x8_t mask)
{
  Platform::Cpu::int64x2_t mask64x2{mask};
  uint64_t mask64 = (mask64x2 | mask64x2.shuffled<1, 1>()).get<0>();
  mask64 |= mask64 >> 32;
  return (mask64 | (mask64 >> 16)) & 0xffff;
}

static uint64_t reduce(Platform::Cpu::int16x16_t mask)
{
  return reduce(mask.lowPart() | mask.highPart());
}

#if 0
static Platform::Cpu::int64x4_t reduce4x4(Platform::Cpu::int16x16_t mask)
{
  using namespace Platform::Cpu;
  mask |= int16x16_t{uint64x4_t{mask} >> 32};
  return int64x4_t{mask | int16x16_t{uint64x4_t{mask} >> 16}} &int64x4_t::populate(0xffff);
}
#endif

typedef AcBitMask<Platform::Cpu::int16x16_t> AcBitMaskx16;

static inline AcBitMaskx16 acBitMaskx16_0() { return makeAcBitMask<Platform::Cpu::int16x16_t, 0, 1, 5, 6, 14, 15, 27, 28, 2, 4, 7, 13, 16, 26, 29, 42>(); };
static inline AcBitMaskx16 acBitMaskx16_1() { return makeAcBitMask<Platform::Cpu::int16x16_t, 3, 8, 12, 17, 25, 30, 41, 43, 9, 11, 18, 24, 31, 40, 44, 53>(); };
static inline AcBitMaskx16 acBitMaskx16_2() { return makeAcBitMask<Platform::Cpu::int16x16_t, 10, 19, 23, 32, 39, 45, 52, 54, 20, 22, 33, 38, 46, 51, 55, 60>(); };
static inline AcBitMaskx16 acBitMaskx16_3() { return makeAcBitMask<Platform::Cpu::int16x16_t, 21, 34, 37, 47, 50, 56, 59, 61, 35, 36, 48, 49, 57, 58, 62, 63>(); };

template<>
FORCE_INLINE uint64_t getAcMask<16>(const int16_t* block, int16_t* dst)
{
  using namespace Platform::Cpu;
  int16x16_t bits0_15 = int16x16_t::zero(), bits16_31 = int16x16_t::zero(), bits32_47 = int16x16_t::zero(), bits48_63 = int16x16_t::zero();
  int16x16_t w0 = int16x16_t::load<true>(block);
  int16x16_t w1 = int16x16_t::load<true>(block + 16);
  int16x16_t w2 = int16x16_t::load<true>(block + 32);
  int16x16_t w3 = int16x16_t::load<true>(block + 48);
  int16x16_t zero = int16x16_t::zero();

  updateMaskBits<int16x16_t, 0x7>(acBitMaskx16_0(), (w0 == zero).mask(), bits0_15, bits16_31, bits32_47, bits48_63);
  w0.onesComplement().store(dst);
  updateMaskBits<int16x16_t, 0xf>(acBitMaskx16_1(), (w1 == zero).mask(), bits0_15, bits16_31, bits32_47, bits48_63);
  w1.onesComplement().store(dst + 16);
  updateMaskBits<int16x16_t, 0xf>(acBitMaskx16_2(), (w2 == zero).mask(), bits0_15, bits16_31, bits32_47, bits48_63);
  w2.onesComplement().store(dst + 32);
  updateMaskBits<int16x16_t, 0xe>(acBitMaskx16_3(), (w3 == zero).mask(), bits0_15, bits16_31, bits32_47, bits48_63);
  w3.onesComplement().store(dst + 48);

#if 0
  int64x4_t bits = reduce4x4(bits0_15) | (reduce4x4(bits16_31) << 16) | (reduce4x4(bits32_47) << 32) | (reduce4x4(bits48_63) << 48);
  int64x2_t bits128 = int64x2_t{bits.lowPart() | bits.highPart()};
  return (bits128 | bits128.shuffled<1, 1>()).get<0>();
#else
  return reduce(bits0_15) | (reduce(bits16_31) << 16) | (reduce(bits32_47) << 32) | (reduce(bits48_63) << 48);
#endif
}

template <>
FORCE_INLINE static uint64_t extract8BitAc<32>(const int16_t* block, int8_t* ac8bit)
{
  using namespace Platform::Cpu;
  typedef SIMD<int16_t, 16> Simd16;
  typedef SIMD<int8_t, 32> Simd8;

  Simd16::Type w0mask = Simd16::Type::create(0, (int16_t)0xffff, (int16_t)0xffff, (int16_t)0xffff, (int16_t)0xffff, (int16_t)0xffff, (int16_t)0xffff, (int16_t)0xffff,
    (int16_t)0xffff, (int16_t)0xffff, (int16_t)0xffff, (int16_t)0xffff, (int16_t)0xffff, (int16_t)0xffff, (int16_t)0xffff, (int16_t)0xffff);
  Simd16::Type w0 = Simd16::load(block) & w0mask, w1 = Simd16::load(block + 16), w2 = Simd16::load(block + 32), w3 = Simd16::load(block + 48);
  bool all8bit = (((Simd16::abs(w0) | Simd16::abs(w1) | Simd16::abs(w2) | Simd16::abs(w3)) & Simd16::populate((int16_t)0xff80)) == Simd16::zero()).allTrue();
  if (!all8bit)
    return 0xffffffffffffffffull;

  Simd8::Type t0, t1, t2, t3;
  Simd16::create4BitKeyInt8LookupTable(w0.onesComplement(), w1.onesComplement(), t0, t1);
  Simd16::create4BitKeyInt8LookupTable(w2.onesComplement(), w3.onesComplement(), t2, t3);

  uint64_t mask0 = lookup8BitAc<32>(Simd8::Type::create(1, 8, 16, 9, 2, 3, 10, 17, 24, 32, 25, 18, 11, 4, 5, 12, 19, 26, 33, 40, 48, 41, 34, 27, 20, 13, 6, 7, 14, 21, 28, 35), t0, t1, t2, t3, ac8bit);
  uint64_t mask1 = lookup8BitAc<32>(Simd8::Type::create(42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23, 30, 37, 44, 51, 58, 59, 52, 45, 38, 31, 39, 46, 53, 60, 61, 54, 47, 55, 62, 63, 0), t0, t1, t2, t3, ac8bit + 32);

  return ~(mask0 | (mask1 << 32));
}

FORCE_INLINE static Platform::Cpu::SIMD<int8_t, 32>::Type lookupAcValues(Platform::Cpu::SIMD<int8_t, 32>::Type indices, Platform::Cpu::SIMD<int8_t, 32>::Type ac,
  Platform::Cpu::SIMD<int8_t, 32>::Type highBits0, Platform::Cpu::SIMD<int8_t, 32>::Type highBits1)
{
  using namespace Platform::Cpu;
  typedef SIMD<int8_t, 32> Simd;
  Simd::Type highBits = indices & Simd::populate((int8_t)0xf0);
  Simd::Type ac0{SIMD<int128_t, 2>::Type::shuffle<0, 0>(ac)};
  Simd::Type ac1{SIMD<int128_t, 2>::Type::shuffle<1, 1>(ac)};

  return (Simd::lookup4BitKeyValues(indices, ac0) & (highBits == highBits0).mask()) | (Simd::lookup4BitKeyValues(indices, ac1) & (highBits == highBits1).mask());
}

template <>
FORCE_INLINE static Platform::Cpu::SIMD<int8_t, 32>::Type lookupAcValues<32, 0>(Platform::Cpu::SIMD<int8_t, 32>::Type indices, Platform::Cpu::SIMD<int8_t, 32>::Type ac)
{
  return lookupAcValues(indices, ac, Platform::Cpu::SIMD<int8_t, 32>::zero(), Platform::Cpu::SIMD<int8_t, 32>::populate(0x10));
}

template <>
FORCE_INLINE static Platform::Cpu::SIMD<int8_t, 32>::Type lookupAcValues<32, 1>(Platform::Cpu::SIMD<int8_t, 32>::Type indices, Platform::Cpu::SIMD<int8_t, 32>::Type ac)
{
  return lookupAcValues(indices, ac, Platform::Cpu::SIMD<int8_t, 32>::populate(0x20), Platform::Cpu::SIMD<int8_t, 32>::populate(0x30));
}

FORCE_INLINE static Platform::Cpu::SIMD<int8_t, 32>::Type lookupAcBitsAndMask(Platform::Cpu::SIMD<int8_t, 32>::Type indices, Platform::Cpu::SIMD<int8_t, 32>::Type& ac, Platform::Cpu::SIMD<int8_t, 32>::Type& mask)
{
  using namespace Platform::Cpu;
  typedef SIMD<int8_t, 32> Simd;

  Simd::Type highBitMask = Simd::populate((int8_t)0xf0);
  Simd::Type highBits = indices & highBitMask;
  Simd::Type ac0{SIMD<int128_t, 2>::Type::shuffle<0, 0>(ac)};
  Simd::Type ac1{SIMD<int128_t, 2>::Type::shuffle<1, 1>(ac)};

  ac = Simd::lookup4BitKeyValues(indices, ac0) & (highBits == Simd::zero()).mask();
  ac |= Simd::lookup4BitKeyValues(indices, ac1) & (highBits == Simd::populate(0x10)).mask();
  return lookupAcBitsAndMask<32>(ac, mask, highBitMask);
}

static Platform::Cpu::SIMD<int8_t, 32>::Type lookupAcBitsAndMask(Platform::Cpu::SIMD<int8_t, 32>::Type indices, Platform::Cpu::SIMD<int8_t, 32>::Type ac01, int8_t* maskedac)
{
  Platform::Cpu::SIMD<int8_t, 32>::Type mask, bits = lookupAcBitsAndMask(indices, ac01, mask);
  (ac01 & mask).store(maskedac);
  return bits;
}

FORCE_INLINE static bool lookupAcHuffmanCodeSizes(const HuffmanEncoder::LookupTable& table,
  Platform::Cpu::SIMD<int8_t, 32>::Type bits, Platform::Cpu::SIMD<int8_t, 32>::Type zeroes, int8_t* codeSizes)
{
  typedef Platform::Cpu::SIMD<int8_t, 32> Simd;
  Simd::Type indexMask = (zeroes > Simd::populate(-1)).mask();
  Simd::Type indexZeroes = zeroes & indexMask & Simd::populate(0xf);

  bits &= indexMask;
  if ((bits < Simd::populate(4)).allTrue())
  {
    Simd::NativeType codeIndices = bits | (indexZeroes << 2);
    return lookupAcHuffmanCodeSizes<32, 1, 6>(&codeIndices, table.m_lowQCodeSize, codeSizes);
  }

  Simd::NativeType codeIndices = bits | (indexZeroes << 3);
  if ((indexZeroes < Simd::populate(8)).allTrue())
    return lookupAcHuffmanCodeSizes<32, 1, 6>(&codeIndices, table.m_highQCodeSize, codeSizes);
  else
    return lookupAcHuffmanCodeSizes<32, 1, 7>(&codeIndices, table.m_highQCodeSize, codeSizes);
}

FORCE_INLINE static int lookupAcHuffmanCodes(const HuffmanEncoder::LookupTable& table,
  Platform::Cpu::SIMD<int8_t, 32>::Type ac, Platform::Cpu::SIMD<int8_t, 32>::Type bits, Platform::Cpu::SIMD<int8_t, 32>::Type mask, Platform::Cpu::SIMD<int8_t, 32>::Type zeroes,
  int8_t* codeSizes, uint8_t* codes8bit, uint16_t* codes16bit, uint32_t* codes32bit, int8_t* codeIndices, int8_t* maskedac)
{
  typedef Platform::Cpu::SIMD<int8_t, 32> Simd;
  Simd::NativeType aci = ac & mask;
  Simd::Type indexMask = (zeroes > Simd::populate(-1)).mask();
  Simd::Type indexZeroes = zeroes & indexMask & Simd::populate(0xf);

  bits &= indexMask;
  if ((bits < Simd::populate(4)).allTrue())
  {
    Simd::NativeType codeIndices = bits | (indexZeroes << 2);
    return lookupAcHuffmanCodes<32, 1>(&codeIndices, &aci, table.m_lowQCodeSize, table.m_lowQCode, codeSizes, codes8bit, codes16bit, codes32bit);
  }
  if ((indexZeroes < Simd::populate(8)).allTrue())
  {
    Simd::NativeType codeIndices = bits | (indexZeroes << 3);
    return lookupAcHuffmanCodes<32, 1>(&codeIndices, &aci, table.m_highQCodeSize, table.m_highQCode, codeSizes, codes8bit, codes16bit, codes32bit);
  }

  Simd::store(maskedac, aci);
  (bits | (zeroes << 4)).store(codeIndices);
  return 0;
}

template <>
FORCE_INLINE bool lookupAcHuffmanCodeSizes<32>(const HuffmanEncoder::LookupTable& table,
  const Platform::Cpu::SIMD<int8_t, 32>::NativeType* indices, const int8_t* ac01,
  const Platform::Cpu::SIMD<int8_t, 32>::NativeType* zeroes, int8_t* codeSizes, int8_t* codeIndices, int8_t* maskedac)
{
  typedef Platform::Cpu::SIMD<int8_t, 32> Simd;

  Simd::Type ac = Simd::load(ac01), mask;
  Simd::Type bits = lookupAcBitsAndMask(indices[0], ac, mask);

  Simd::store(maskedac, ac & mask);
  (bits | (Simd::Type{zeroes[0]} << 4)).store(codeIndices);
  return lookupAcHuffmanCodeSizes(table, bits, Simd::Type{zeroes[0]}, codeSizes);
}

template <>
int lookupAcHuffmanCodes<32>(const HuffmanEncoder::LookupTable& table,
  const Platform::Cpu::SIMD<int8_t, 32>::NativeType* indices, const int8_t* ac01,
  const Platform::Cpu::SIMD<int8_t, 32>::NativeType* zeroes,
  int8_t* codeSizes, uint8_t* codes8bit, uint16_t* codes16bit, uint32_t* codes32bit,
  int8_t* codeIndices, int8_t* maskedac)
{
  typedef Platform::Cpu::SIMD<int8_t, 32> Simd;

  Simd::Type ac = Simd::load(ac01), mask;
  Simd::Type bits = lookupAcBitsAndMask(indices[0], ac, mask);
  return lookupAcHuffmanCodes(table, ac, bits, mask, Simd::Type{zeroes[0]}, codeSizes, codes8bit, codes16bit, codes32bit, codeIndices, maskedac);
}

FORCE_INLINE static Platform::Cpu::SIMD<int8_t, 32>::Type lookupLowAcBitsAndMask(Platform::Cpu::SIMD<int8_t, 32>::Type indices,
  Platform::Cpu::SIMD<int8_t, 32>::Type ac01, Platform::Cpu::SIMD<int8_t, 32>::Type ac23, 
  Platform::Cpu::SIMD<int8_t, 32>::Type& aci, Platform::Cpu::SIMD<int8_t, 32>::Type& mask)
{
  using namespace Platform::Cpu;
  typedef SIMD<int8_t, 32> Simd;

  Simd::Type highBitMask = Simd::populate((int8_t)0xf0);
  Simd::Type highBits = indices & highBitMask;
  Simd::Type ac0{SIMD<int128_t, 2>::Type::shuffle<0, 0>(ac01)};
  Simd::Type ac1{SIMD<int128_t, 2>::Type::shuffle<1, 1>(ac01)};

  aci = Simd::lookup4BitKeyValues(indices, ac0) & (highBits == Simd::zero()).mask();
  aci |= Simd::lookup4BitKeyValues(indices, ac1) & (highBits == Simd::populate(0x10)).mask();
  //  if (!(highBits < Simd::populate(0x20)).allTrue())
  {
    Simd::Type ac2{SIMD<int128_t, 2>::Type::shuffle<0, 0>(ac23)};
    Simd::Type ac3{SIMD<int128_t, 2>::Type::shuffle<1, 1>(ac23)};
    aci |= Simd::lookup4BitKeyValues(indices, ac2) & (highBits == Simd::populate(0x20)).mask();
    aci |= Simd::lookup4BitKeyValues(indices, ac3) & (highBits == Simd::populate(0x30)).mask();
  }
  return lookupAcBitsAndMask<32>(aci, mask, highBitMask);
}

template <>
int lookupLowAcHuffmanCodes<32>(const HuffmanEncoder::LookupTable& table,
  const Platform::Cpu::SIMD<int8_t, 32>::NativeType* indices, const int8_t* ac, const Platform::Cpu::SIMD<int8_t, 32>::NativeType* zeroes,
  int8_t* codeSizes, uint8_t* codes8bit, uint16_t* codes16bit, uint32_t* codes32bit, int8_t* codeIndices, int8_t* maskedac)
{
  using namespace Platform::Cpu;
  typedef SIMD<int8_t, 32> Simd;

  Simd::Type aci, mask;
  Simd::Type bits = lookupLowAcBitsAndMask(indices[0], Simd::load(ac), Simd::load(ac + 32), aci, mask);
  return lookupAcHuffmanCodes(table, aci, bits, mask, Simd::Type{zeroes[0]}, codeSizes, codes8bit, codes16bit, codes32bit, codeIndices, maskedac);
}

template <>
int64_t HuffmanEncoder::encodeBlocksImplementation<16, HuffmanEncoder::Low>(const int16_t* block, const int* mcuComponents, int mcuBlockCount,
  const HuffmanEncoder* componentEncoders, const int* componentEncoderIndices, int* componentDc, int mcuCount,
  uint64_t* output, int64_t outputOffset, int64_t outputSizeInItems)
{
  return encodeBlocks<16, Low>(block, mcuComponents, mcuBlockCount, componentEncoders, componentEncoderIndices, componentDc, mcuCount, output, outputOffset, outputSizeInItems);
}

template <>
int64_t HuffmanEncoder::encodeBlocksImplementation<16, HuffmanEncoder::Medium>(const int16_t* block, const int* mcuComponents, int mcuBlockCount,
  const HuffmanEncoder* componentEncoders, const int* componentEncoderIndices, int* componentDc, int mcuCount,
  uint64_t* output, int64_t outputOffset, int64_t outputSizeInItems)
{
  return encodeBlocks<16, Medium>(block, mcuComponents, mcuBlockCount, componentEncoders, componentEncoderIndices, componentDc, mcuCount, output, outputOffset, outputSizeInItems);
}

template <>
int64_t HuffmanEncoder::encodeBlocksImplementation<16, HuffmanEncoder::High>(const int16_t* block, const int* mcuComponents, int mcuBlockCount,
  const HuffmanEncoder* componentEncoders, const int* componentEncoderIndices, int* componentDc, int mcuCount,
  uint64_t* output, int64_t outputOffset, int64_t outputSizeInItems)
{
  return encodeBlocks<16, High>(block, mcuComponents, mcuBlockCount, componentEncoders, componentEncoderIndices, componentDc, mcuCount, output, outputOffset, outputSizeInItems);
}

#else // defined(PLATFORM_CPU_FEATURE_INT16x16)

template <>
int64_t HuffmanEncoder::encodeBlocksImplementation<16, HuffmanEncoder::Low>(const int16_t*, const int*, int, const HuffmanEncoder*, const int*, int*, int, uint64_t*, int64_t, int64_t)
{
  assert(false);
  return 0;
}

template <>
int64_t HuffmanEncoder::encodeBlocksImplementation<16, HuffmanEncoder::Medium>(const int16_t*, const int*, int, const HuffmanEncoder*, const int*, int*, int, uint64_t*, int64_t, int64_t)
{
  assert(false);
  return 0;
}

template <>
int64_t HuffmanEncoder::encodeBlocksImplementation<16, HuffmanEncoder::High>(const int16_t*, const int*, int, const HuffmanEncoder*, const int*, int*, int, uint64_t*, int64_t, int64_t)
{
  assert(false);
  return 0;
}

template <>
static uint64_t extract8BitAc<32>(const int16_t*, int8_t*)
{
  return 0xffffffffffffffffull;
}

template<> static void lookupAcCodeIndices<32>(const Platform::Cpu::SIMD<int8_t, 32>::NativeType*, const int8_t*, const Platform::Cpu::SIMD<int8_t, 32>::NativeType*, int8_t*, int8_t*) {}
template<> static void lookupAcCodeLowIndices<32>(const Platform::Cpu::SIMD<int8_t, 32>::NativeType*, const int8_t*, const Platform::Cpu::SIMD<int8_t, 32>::NativeType*, int8_t*, int8_t*) {}
template<> static void lookupAcCodeHighIndices<32>(const Platform::Cpu::SIMD<int8_t, 32>::NativeType*, const int8_t*, const Platform::Cpu::SIMD<int8_t, 32>::NativeType*, int8_t*, int8_t*) {}

#endif // defined(PLATFORM_CPU_FEATURE_INT16x16)

int HuffmanEncoderOptions::detectSimdLength(int lengthLimit)
{
  return Platform::Cpu::SimdDetector<int16_t>::maxSimdLength(0, lengthLimit);
}

}
