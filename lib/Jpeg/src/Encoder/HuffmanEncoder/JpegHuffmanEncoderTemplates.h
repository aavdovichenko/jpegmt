#include "JpegHuffmanEncoder.h"

#include <Helper/Platform/Cpu/cpu.h>
#include <Helper/Platform/Cpu/intrinsics.h>
#include <Helper/Platform/Cpu/simd.h>

#include <Jpeg/JpegDCT.h>

#include "../Common.h"
#include "JpegHuffmanEncoderUtils.h"

#if defined(DEBUG) || defined(_DEBUG)
#define COLLECT_BLOCK_STATISITICS
#define COLLECT_KEY_STATISITICS
#endif

#if defined(COLLECT_BLOCK_STATISITICS)
struct BlockStatistics
{
  struct KeyStatistics
  {
    int64_t lessThan4BitKey = 0;
    int64_t lessThan5BitKey = 0;
    int64_t lessThan6BitKey = 0;

    inline void update(int key);
  };

  int64_t totalBlockCount = 0;
  int64_t zeroAcBlockCount = 0;
  int64_t lessThan2MaxRunBlocks = 0;
  int64_t lessThan4MaxRunBlocks = 0;
  int64_t lessThan8MaxRunBlocks = 0;
  int64_t lessThan16MaxRunBlocks = 0;
  int64_t lessThan4BitAcBlocks = 0;
  int64_t lessThan5BitAcBlocks = 0;
  int64_t lessThan6BitAcBlocks = 0;
  int64_t lessThan7BitAcBlocks = 0;
  KeyStatistics lowQLookupKey;
  KeyStatistics midQLookupKey;
  KeyStatistics highQLookupKey;
  int64_t totalRunCount = 0;
  int64_t blockCountHistogram[64] = {};
  int64_t runCountHistogram[64] = {};

  struct Keys
  {
    int maxLowQLookupKey = 0, maxMidQLookupKey = 0, maxHighQLookupKey = 0, maxRunZeros = 0, maxAcBits = 0;

    inline void update(int acbits, int zeros);
  };

  inline void addBlock(uint64_t mask);
  inline void updateKeyStatistics(const Keys& keys);
};

inline void BlockStatistics::addBlock(uint64_t mask)
{
  totalBlockCount++;
  if (!mask)
    zeroAcBlockCount++;
  int runCount = Platform::Cpu::popcnt<uint64_t>(mask);
  totalRunCount += mask ? runCount : 0;
  blockCountHistogram[runCount]++;
  runCountHistogram[runCount] += runCount;
}

inline void BlockStatistics::KeyStatistics::update(int key)
{
  if (key < 16)
    lessThan4BitKey++;
  if (key < 32)
    lessThan5BitKey++;
  if (key < 64)
    lessThan6BitKey++;
}

inline void BlockStatistics::updateKeyStatistics(const Keys& keys)
{
  if (keys.maxRunZeros < 2)
    lessThan2MaxRunBlocks++;
  if (keys.maxRunZeros < 4)
    lessThan4MaxRunBlocks++;
  if (keys.maxRunZeros < 8)
    lessThan8MaxRunBlocks++;
  if (keys.maxRunZeros < 16)
    lessThan16MaxRunBlocks++;
  if (keys.maxAcBits < 4)
    lessThan4BitAcBlocks++;
  if (keys.maxAcBits < 5)
    lessThan5BitAcBlocks++;
  if (keys.maxAcBits < 6)
    lessThan6BitAcBlocks++;
  if (keys.maxAcBits < 7)
    lessThan7BitAcBlocks++;
  lowQLookupKey.update(keys.maxLowQLookupKey);
  midQLookupKey.update(keys.maxMidQLookupKey);
  highQLookupKey.update(keys.maxHighQLookupKey);
}

inline void BlockStatistics::Keys::update(int acbits, int zeros)
{
  int lowQLookupKey = (acbits & 0x3) + (zeros << 2) + ((acbits & 0xc) << 4);
  int midQLookupKey = (acbits & 0x7) + (zeros << 3) + ((acbits & 0x8) << 4);
  int highQLookupKey = acbits + (zeros << 4);
  if (lowQLookupKey > maxLowQLookupKey)
    maxLowQLookupKey = lowQLookupKey;
  if (midQLookupKey > maxMidQLookupKey)
    maxMidQLookupKey = midQLookupKey;
  if (highQLookupKey > maxHighQLookupKey)
    maxHighQLookupKey = highQLookupKey;
  if (zeros > maxRunZeros)
    maxRunZeros = zeros;
  if (acbits > maxAcBits)
    maxAcBits = acbits;
}

extern BlockStatistics blockStatistics;
#endif

static int32_t maskTable[16] = {
  0x0000, 0x0001, 0x0003, 0x0007,
  0x000f, 0x001f, 0x003f, 0x007f,
  0x00ff, 0x01ff, 0x03ff, 0x07ff,
  0x0fff, 0x1fff, 0x3fff, 0x7fff,
};

namespace
{

struct BitCountTable
{
  uint8_t m_table[65536];

  BitCountTable()
  {
    auto zeroEntry = m_table + 32768;

    zeroEntry[0] = zeroEntry[-1] = 0;
    for (int i = 1; i < 32768; i++)
      zeroEntry[i] = zeroEntry[-i - 1] = Platform::Cpu::mostSignificantSetBit<uint32_t>((uint32_t)i) + 1;
  }

  int8_t valueBits(int value) const
  {
    return m_table[32768 + value];
  }
};

BitCountTable bitCountTable;

}

namespace Jpeg
{

namespace
{

template <bool nativeByteOrder>
struct RegisterBitsBuffer
{
  uint64_t* m_output;
  int64_t m_outputOffset;
  int m_freeBits;
  uint64_t m_bufferedBits;

  constexpr static int WordBits = 64;

  FORCE_INLINE RegisterBitsBuffer(uint64_t* output, int64_t outputOffset) :
    m_output(output), m_outputOffset(bitWord<uint64_t>(outputOffset)),
    m_freeBits(WordBits - wordBitNum<uint64_t>(outputOffset)), m_bufferedBits((nativeByteOrder ? output[m_outputOffset] : fromBigEndian(output[m_outputOffset])) >> m_freeBits)
  {
  }

  FORCE_INLINE void putBits(int64_t value, int32_t valueBits)
  {
    m_freeBits -= valueBits;
    if (m_freeBits >= 0)
    {
      m_bufferedBits = (m_bufferedBits << valueBits) | value;
      return;
    }

    uint64_t bufferedBits = (m_bufferedBits << (valueBits + m_freeBits)) | (value >> -m_freeBits);
    m_output[m_outputOffset++] = nativeByteOrder ? bufferedBits : toBigEndian(bufferedBits);
    m_freeBits += sizeof(m_bufferedBits) * 8;
    m_bufferedBits = value;
  }

  FORCE_INLINE void putCode(int32_t value, uint8_t valueBits, const HuffmanEncoder::LookupTable& lookupTable, uint8_t index)
  {
    int32_t code = lookupTable.getCode(index);
    int32_t codeBits = lookupTable.getSize(index);

//    value &= (((int32_t)1) << valueBits) - 1;
    value &= maskTable[valueBits];
    putBits(code | value, codeBits);
  }

  FORCE_INLINE void putCodePair(int32_t value0, int32_t value1, uint8_t value0Bits, uint8_t value1Bits,
    const HuffmanEncoder::LookupTable& lookupTable, uint8_t index0, uint8_t index1)
  {
    int32_t code0 = lookupTable.getCode(index0);
    int32_t code0Bits = lookupTable.getSize(index0);
    int32_t code1 = lookupTable.getCode(index1);
    int32_t code1Bits = lookupTable.getSize(index1);

//    value0 &= (((int32_t)1) << value0Bits) - 1;
    value0 &= maskTable[value0Bits];
//    value1 &= (((int32_t)1) << value1Bits) - 1;
    value1 &= maskTable[value1Bits];
    putBits(((int64_t)(value0 | code0) << (value1Bits + code1Bits)) | (value1 | code1), code0Bits + code1Bits);
  }

  FORCE_INLINE int64_t flush()
  {
    if (m_freeBits < 64)
      m_output[m_outputOffset] = nativeByteOrder ? (m_bufferedBits << m_freeBits) : toBigEndian(m_bufferedBits << m_freeBits);
    return (m_outputOffset + 1) * WordBits - m_freeBits;
  }
};

static constexpr int16_t indexBitMask(int index, int w)
{
  return index > w * 16 && index <= (w + 1) * 16 ? 1 << (index - w * 16 - 1) : 0;
}

template <typename T, int w, int... I>
T makeAcBitMaskBits()
{
  return T::create((indexBitMask(I, w))...);
}

template <typename T>
struct AcBitMask
{
  T bits_0_15, bits_16_31, bits_32_47, bits_48_63;
};

template <typename T, int... I>
AcBitMask<T> makeAcBitMask()
{
  return AcBitMask<T>{makeAcBitMaskBits<T, 0, I...>(), makeAcBitMaskBits<T, 1, I...>(), makeAcBitMaskBits<T, 2, I...>(), makeAcBitMaskBits<T, 3, I...>()};
}

template <typename T, int bitWords>
void updateMaskBits(const AcBitMask<T>& bitMask, T acMask, T& bits0_15, T& bits16_31, T& bits32_47, T& bits48_63)
{
  using namespace Platform::Cpu;

  if (bitWords & 1)
    bits0_15 |= bitMask.bits_0_15.andNot(acMask);
  if (bitWords & 2)
    bits16_31 |= bitMask.bits_16_31.andNot(acMask);
  if (bitWords & 4)
    bits32_47 |= bitMask.bits_32_47.andNot(acMask);
  if (bitWords & 8)
    bits48_63 |= bitMask.bits_48_63.andNot(acMask);
}

}

template <int SimdLength> static uint64_t getAcMask(const int16_t* block, int16_t* dst);

static int32_t acMask(uint8_t acbits)
{
  //  return (1 << acbits) - 1;
  return maskTable[acbits];
}

namespace
{
  struct AcCode
  {
    uint32_t code;
    int32_t size;
  };
}

FORCE_INLINE static AcCode getMaskedAcHuffmanCode(const HuffmanEncoder::LookupTable& acTable, int16_t maskedAc, uint8_t codeIndex)
{
  return AcCode{acTable.getCode(codeIndex) | maskedAc, acTable.getSize(codeIndex)};
}

static AcCode getAcHuffmanCode(const HuffmanEncoder::LookupTable& acTable, int16_t ac, uint8_t acbits, uint8_t cntZeros)
{
  uint8_t index = 16 * cntZeros + acbits;

  return AcCode{acTable.getCode(index) | (ac & acMask(acbits)), acTable.getSize(index)};
}

static AcCode getAcHuffmanCode(const HuffmanEncoder::LookupTable& acTable, int16_t ac, uint8_t cntZeros)
{
  return getAcHuffmanCode(acTable, ac, bitCountTable.valueBits(ac), cntZeros);
}

//#define ZIGZAG_ORDER_AC

static int getAcIndex(int8_t bitIndex)
{
#ifdef ZIGZAG_ORDER_AC
  return bitIndex;
#else
  return Dct::m_zigzagOrder[bitIndex + 1];
#endif
}

namespace
{
template <int Bytes>
struct LookupTableValue;

template <>
struct LookupTableValue<4>
{
  typedef uint32_t Type;
};

template <>
struct LookupTableValue<8>
{
  typedef uint64_t Type;
};

}

template<int Bits>
struct RunsLookupTable 
{
  typedef typename LookupTableValue<Bits < 8 ? 4 : (Bits < 16 ? 8 : 16)>::Type ValueType;
  static constexpr uint32_t BitCount = Bits;
  static constexpr uint32_t KeyCount = 1 << Bits;
  static constexpr uint32_t ValueCount = 1 + Bits;
  static constexpr uint32_t DstBufferPadding = 8;
  ValueType m_table[KeyCount] = {};
  ValueType m_offsets[64] = {};

  RunsLookupTable();

  int getMaskAcIndices(uint64_t mask, int8_t* indices) const;

private:
  int getKeyRuns(int key, int firstRun, int8_t* indices) const;
};

template<int Bits>
RunsLookupTable<Bits>::RunsLookupTable()
{
  static_assert(Bits < 16, "not supported");
  for(uint32_t key = 0; key < KeyCount; key++)
  {
    uint8_t* entry = (uint8_t*)&m_table[key];
    int8_t bit = -1;

    entry[0] = Platform::Cpu::popcnt(key);
    for(uint32_t index = 1, mask = key; mask; index++)
    {
      int runLength = Platform::Cpu::leastSignificantSetBit(mask) + 1;
      mask >>= runLength;
      bit += runLength;
      entry[index % sizeof(ValueType)] |= bit << ((index / sizeof(ValueType)) * 4);
    }
  }

  for(int i = 0; i < 64; i++)
  {
    ValueType offset = 0;
    for (int j = 0; j < sizeof(ValueType); j++)
      offset |= (ValueType)i << (j * 8);
    m_offsets[i] = offset;
  }
}

template<int Bits>
FORCE_INLINE int RunsLookupTable<Bits>::getKeyRuns(int key, int runOffset, int8_t* indices) const
{
  constexpr int runCountShift = Platform::Cpu::byteOrder == Platform::Cpu::LittleEndian ? 0 : (sizeof(ValueType) - 1) * 8;
  constexpr ValueType firstRunOffset = std::numeric_limits<ValueType>::max() << runCountShift;
  constexpr ValueType mask = Platform::Cpu::byteOrder == Platform::Cpu::LittleEndian ? std::numeric_limits<ValueType>::max() << 8 : std::numeric_limits<ValueType>::max() >> 8;
  ValueType keyIndices = m_table[key];
  ValueType offset = m_offsets[runOffset];
  int keyRunCount = (keyIndices & ((ValueType)0xf << runCountShift)) >> runCountShift;

  if (sizeof(ValueType) == 4)
  {
    *(uint64_t*)indices = ((keyIndices & (0x0f0f0f0f & mask)) + offset + firstRunOffset) | ((uint64_t)(((keyIndices & 0xf0f0f0f0) >> 4) + offset) << 32);
  }
  if (sizeof(ValueType) == 8)
  {
    ((uint64_t*)indices)[0] = (keyIndices & (0x0f0f0f0f0f0f0f0full & mask)) + offset + firstRunOffset;
    ((uint64_t*)indices)[1] = ((keyIndices & 0xf0f0f0f0f0f0f0f0ull) >> 4) + offset;
  }
  assert(indices[0] == runOffset - 1);

  return keyRunCount + 1;
}

template<int Bits>
FORCE_INLINE int RunsLookupTable<Bits>::getMaskAcIndices(uint64_t mask, int8_t* indices) const
{
  int runCount = 0;
  for (int bitIndex = -1; mask; bitIndex += Bits) // 7/13/20/53 runs average for 75/90/95/100% quality respectively
  {
    int runLength = Platform::Cpu::leastSignificantSetBit<uint64_t>(mask) + 1;
    int key = (mask >> runLength) & ((1 << Bits) - 1);

    mask >>= std::min(runLength + Bits, 63);
    bitIndex += runLength;
    runCount += getKeyRuns(key, bitIndex + 1, indices + runCount);
  }

  return runCount;
}

static RunsLookupTable<7> runsLookupTable7Bit;
static RunsLookupTable<11> runsLookupTable11Bit;

template <int SimdBytes>
uint64_t extract8BitAc(const int16_t* block, int8_t* ac8bit);

template <int SimdBytes, int tableMask = 0xf>
static uint64_t lookup8BitAc(typename Platform::Cpu::SIMD<int8_t, SimdBytes>::Type key,
  typename Platform::Cpu::SIMD<int8_t, SimdBytes>::Type table0, typename Platform::Cpu::SIMD<int8_t, SimdBytes>::Type table1, 
  typename Platform::Cpu::SIMD<int8_t, SimdBytes>::Type table2, typename Platform::Cpu::SIMD<int8_t, SimdBytes>::Type table3, int8_t* ac8bit)
{
  typedef Platform::Cpu::SIMD<int8_t, SimdBytes> Simd;
  typedef typename Simd::Type SimdType;

  SimdType highBitMask = Simd::populate((int8_t)0xf0);
  SimdType keyHighBits = key & highBitMask;
  SimdType highBit1 = Simd::populate(0x10), highBit2 = Simd::populate(0x20), highBit3 = Simd::populate(0x30);
  SimdType ac = Simd::zero();
  if (tableMask & 1)
    ac |= Simd::lookup4BitKeyValues(key, table0) & (keyHighBits == Simd::zero()).mask();
  if (tableMask & 2)
    ac |= Simd::lookup4BitKeyValues(key, table1) & (keyHighBits == highBit1).mask();
  if (tableMask & 4)
    ac |= Simd::lookup4BitKeyValues(key, table2) & (keyHighBits == highBit2).mask();
  if (tableMask & 8)
    ac |= Simd::lookup4BitKeyValues(key, table3) & (keyHighBits == highBit3).mask();
  ac.store(ac8bit);

  return (ac == Simd::zero()).bitMask();
}

template <int SimdBytes>
static typename Platform::Cpu::SIMD<int8_t, SimdBytes>::Type lookupAcBitsAndMask(typename Platform::Cpu::SIMD<int8_t, SimdBytes>::Type ac,
  typename Platform::Cpu::SIMD<int8_t, SimdBytes>::Type& mask, typename Platform::Cpu::SIMD<int8_t, SimdBytes>::Type highBitMask)
{
  typedef Platform::Cpu::SIMD<int8_t, SimdBytes> Simd;
  typedef Platform::Cpu::SIMD<uint8_t, SimdBytes> USimd;
  typedef typename Simd::Type SimdType;
  SimdType absAc = Simd::select(ac < Simd::zero(), ~ac, ac);
  SimdType bitsTable = Simd::create4BitLookupTable(0, 1, 2, 2, 3, 3, 3, 3, 4, 4, 4, 4, 4, 4, 4, 4);
  SimdType maskTable = Simd::create4BitLookupTable(0, 1, 3, 3, 7, 7, 7, 7, 15, 15, 15, 15, 15, 15, 15, 15);
  SimdType bits = Simd::lookup4BitKeyValues(absAc, bitsTable);
  mask = Simd::lookup4BitKeyValues(absAc, maskTable);

  typename Simd::ConditionType noHighBits = (absAc & highBitMask) == Simd::zero();
  if (!noHighBits.allTrue())
  {
    SimdType highBitsTable = Simd::create4BitLookupTable(4, 5, 6, 6, 7, 7, 7, 7, 8, 8, 8, 8, 8, 8, 8, 8);
    SimdType highBitMaskTable = Simd::create4BitLookupTable(0, 31, 63, 63, 127, 127, 127, 127, -1, -1, -1, -1, -1, -1, -1, -1);
    absAc = SimdType{typename USimd::Type{absAc} >> 4};
    bits = noHighBits.select(bits, Simd::lookup4BitKeyValues(absAc, highBitsTable));
    mask |= Simd::lookup4BitKeyValues(absAc, highBitMaskTable);
  }

  return bits;
}

template <int SimdBytes>
static typename Platform::Cpu::SIMD<int8_t, SimdBytes>::Type lookupAcBitsAndMask(typename Platform::Cpu::SIMD<int8_t, SimdBytes>::Type ac,
  int8_t* maskedac, typename Platform::Cpu::SIMD<int8_t, SimdBytes>::Type highBitMask)
{
  typename Platform::Cpu::SIMD<int8_t, SimdBytes>::Type mask, bits = lookupAcBitsAndMask<SimdBytes>(ac, mask, highBitMask);
  (ac & mask).store(maskedac);
  return bits;
}

template <int SimdBytes, int wordIndex>
static typename Platform::Cpu::SIMD<int8_t, SimdBytes>::Type lookupAcValues(typename Platform::Cpu::SIMD<int8_t, SimdBytes>::Type indices, typename Platform::Cpu::SIMD<int8_t, SimdBytes>::Type ac)
{
  (void)indices; (void)ac;
  return Platform::Cpu::SIMD<int8_t, SimdBytes>::zero();
}

template <int SimdBytes, int minAcIndex, int maxAcIndex>
static typename Platform::Cpu::SIMD<int8_t, SimdBytes>::Type lookupAcValues(typename Platform::Cpu::SIMD<int8_t, SimdBytes>::Type indices, const int8_t* ac)
{
  typedef Platform::Cpu::SIMD<int8_t, SimdBytes> Simd;

  constexpr int w0 = minAcIndex / SimdBytes, w1 = maxAcIndex / SimdBytes;
  typename Simd::Type aci = lookupAcValues<SimdBytes, w0>(indices, Simd::load(ac + w0 * SimdBytes));
  if (w0 + 1 <= w1)
    aci |= lookupAcValues<SimdBytes, w0 + 1>(indices, Simd::load(ac + (w0 + 1) * SimdBytes));
  if (w0 + 2 <= w1)
    aci |= lookupAcValues<SimdBytes, w0 + 2>(indices, Simd::load(ac + (w0 + 2) * SimdBytes));
  if (w0 + 3 <= w1)
    aci |= lookupAcValues<SimdBytes, w0 + 3>(indices, Simd::load(ac + (w0 + 3) * SimdBytes));
  return aci;
}

template <int SimdBytes, int minAcIndex, int maxAcIndex>
static void lookupAcCodeIndices(typename Platform::Cpu::SIMD<int8_t, SimdBytes>::Type indices, const int8_t* ac,
  typename Platform::Cpu::SIMD<int8_t, SimdBytes>::Type zeroes, uint8_t* codeIndices, uint8_t* maskedac)
{
  typedef Platform::Cpu::SIMD<int8_t, SimdBytes> Simd;
  typedef typename Simd::Type SimdType;

  SimdType aci = lookupAcValues<SimdBytes, minAcIndex, maxAcIndex>(indices, ac);
  SimdType mask, bits = lookupAcBitsAndMask<SimdBytes>(aci, mask, Simd::populate((int8_t)0xf0));
  (aci & mask).store((int8_t*)maskedac);
  (bits | (zeroes << 4)).store((int8_t*)codeIndices);
}

#if 1
template<int SimdBytes>
void storeHuffmanCodes(typename Platform::Cpu::SIMD<int8_t, SimdBytes>::Type code0, typename Platform::Cpu::SIMD<int8_t, SimdBytes>::Type code1, uint16_t* codes16Bit)
{
  typedef typename Platform::Cpu::SIMD<int16_t, SimdBytes/2>::Type SimdType;
  SimdType w0, w1;
  SimdType::fromInt8Components(code0, code1, w0, w1);
  w0.store((int16_t*)codes16Bit);
  w1.store((int16_t*)codes16Bit + SimdBytes/2);
}

template<int SimdBytes>
void storeHuffmanCodes(typename Platform::Cpu::SIMD<int8_t, SimdBytes>::Type code0,
  typename Platform::Cpu::SIMD<int8_t, SimdBytes>::Type code1, typename Platform::Cpu::SIMD<int8_t, SimdBytes>::Type code2, uint32_t* codes24bit)
{
  typedef typename Platform::Cpu::SIMD<int32_t, SimdBytes / 4>::Type SimdType;
  SimdType w0, w1, w2, w3;
  SimdType::fromInt8Components(code0, code1, code2, w0, w1, w2, w3);
  w0.store((int32_t*)codes24bit);
  w1.store((int32_t*)codes24bit + SimdBytes / 4);
  w2.store((int32_t*)codes24bit + SimdBytes / 2);
  w3.store((int32_t*)codes24bit + 3 * (SimdBytes / 4));
}

template<int SimdBytes, int count, int indexBits>
FORCE_INLINE static bool lookupAcHuffmanCodeSizes(const typename Platform::Cpu::SIMD<int8_t, SimdBytes>::NativeType* codeIndices,  const int8_t (*sizeTable)[32], int8_t* codeSizes)
{
  typedef Platform::Cpu::SIMD<int8_t, SimdBytes> Simd;
  typedef Platform::Cpu::SIMD<int32_t, SimdBytes/4> Simd32;
  typedef typename Simd::Type SimdType;
  typedef typename Simd32::Type Simd32Type;

  bool sizeSumFitTo64 = true;
  for (int i = 0; i < count; i++)
  {
    SimdType highBits = SimdType{codeIndices[i]} & Simd::populate((0xffu >> (8 - indexBits)) & 0xf0);
    SimdType sizes = Simd::lookup4BitKeyValues(codeIndices[i], Simd::load(sizeTable[0])) & (highBits == Simd::zero()).mask();
    if (indexBits > 4)
      sizes |= Simd::lookup4BitKeyValues(codeIndices[i], Simd::load(sizeTable[1])) & (highBits == Simd::populate(0x10)).mask();
    if(indexBits > 5)
    {
      sizes |= Simd::lookup4BitKeyValues(codeIndices[i], Simd::load(sizeTable[2])) & (highBits == Simd::populate(0x20)).mask();
      sizes |= Simd::lookup4BitKeyValues(codeIndices[i], Simd::load(sizeTable[3])) & (highBits == Simd::populate(0x30)).mask();
    }
    if (indexBits > 6)
    {
      sizes |= Simd::lookup4BitKeyValues(codeIndices[i], Simd::load(sizeTable[4])) & (highBits == Simd::populate(0x40)).mask();
      sizes |= Simd::lookup4BitKeyValues(codeIndices[i], Simd::load(sizeTable[5])) & (highBits == Simd::populate(0x50)).mask();
      sizes |= Simd::lookup4BitKeyValues(codeIndices[i], Simd::load(sizeTable[6])) & (highBits == Simd::populate(0x60)).mask();
      sizes |= Simd::lookup4BitKeyValues(codeIndices[i], Simd::load(sizeTable[7])) & (highBits == Simd::populate(0x70)).mask();
    }
    sizes.store(codeSizes + i * SimdBytes);

    SimdType sizeSum = sizes + SimdType{Simd32Type{sizes} << 8};
    sizeSum += SimdType{Simd32Type{sizeSum} << 16};
    if (!(sizeSum > Simd::populate(64)).allFalse())
      sizeSumFitTo64 = false;
  }

  return sizeSumFitTo64;
}

template<int SimdBytes, int count>
FORCE_INLINE static int lookupAcHuffmanCodes(const typename Platform::Cpu::SIMD<int8_t, SimdBytes>::NativeType* codeIndices,
  const typename Platform::Cpu::SIMD<int8_t, SimdBytes>::NativeType* ac, const int8_t (*sizeTable)[32], const int8_t (*codeTable)[4][32],
  int8_t* codeSizes, uint8_t* codes8bit, uint16_t* codes16bit, uint32_t* codes32bit)
{
  typedef Platform::Cpu::SIMD<int8_t, SimdBytes> Simd;
  typedef typename Simd::Type SimdType;

  SimdType sizes[count], code0[count];
  SimdType mask0[count], mask1[count], mask2[count], mask3[count];
  for (int i = 0; i < count; i++)
  {
    SimdType highBits = SimdType{codeIndices[i]} & Simd::populate(0x30);
    mask0[i] = (highBits == Simd::zero()).mask();
    mask1[i] = (highBits == Simd::populate(0x10)).mask();
    mask2[i] = (highBits == Simd::populate(0x20)).mask();
    mask3[i] = (highBits == Simd::populate(0x30)).mask();
  }
  bool all8Bit = true;
  for (int i = 0; i < count; i++)
  {
    sizes[i] = Simd::lookup4BitKeyValues(codeIndices[i], Simd::load(sizeTable[0])) & mask0[i];
    code0[i] = Simd::lookup4BitKeyValues(codeIndices[i], Simd::load(codeTable[0][0])) & mask0[i];
    sizes[i] |= Simd::lookup4BitKeyValues(codeIndices[i], Simd::load(sizeTable[1])) & mask1[i];
    code0[i] |= Simd::lookup4BitKeyValues(codeIndices[i], Simd::load(codeTable[0][1])) & mask1[i];
//    if (!(highBits[i] < Simd::populate(0x20)).allTrue())
    {
      sizes[i] |= Simd::lookup4BitKeyValues(codeIndices[i], Simd::load(sizeTable[2])) & mask2[i];
      code0[i] |= Simd::lookup4BitKeyValues(codeIndices[i], Simd::load(codeTable[0][2])) & mask2[i];
      sizes[i] |= Simd::lookup4BitKeyValues(codeIndices[i], Simd::load(sizeTable[3])) & mask3[i];
      code0[i] |= Simd::lookup4BitKeyValues(codeIndices[i], Simd::load(codeTable[0][3])) & mask3[i];
    }
    code0[i] |= SimdType{ac[i]};
    sizes[i].store(codeSizes + i * SimdBytes);
    if (!(sizes[i] > Simd::populate(8)).allFalse())
      all8Bit = false;
  }
  if (all8Bit)
  {
    for (int i = 0; i < count; i++)
      code0[i].store((int8_t*)codes8bit + i * SimdBytes);
    return 8;
  }

  SimdType code1[count];
  bool all16Bit = true;
  for (int i = 0; i < count; i++)
  {
    code1[i] = Simd::lookup4BitKeyValues(codeIndices[i], Simd::load(codeTable[1][0])) & mask0[i];
    code1[i] |= Simd::lookup4BitKeyValues(codeIndices[i], Simd::load(codeTable[1][1])) & mask1[i];
    code1[i] |= Simd::lookup4BitKeyValues(codeIndices[i], Simd::load(codeTable[1][2])) & mask2[i];
    code1[i] |= Simd::lookup4BitKeyValues(codeIndices[i], Simd::load(codeTable[1][3])) & mask3[i];
    if (!(sizes[i] > Simd::populate(16)).allFalse())
      all16Bit = false;
  }
  if (all16Bit)
  {
    for (int i = 0; i < count; i++)
      storeHuffmanCodes<SimdBytes>(code0[i], code1[i], codes16bit + i * SimdBytes);
    return 16;
  }

  for (int i = 0; i < count; i++)
  {
    SimdType code2 = Simd::lookup4BitKeyValues(codeIndices[i], Simd::load(codeTable[2][0])) & mask0[i];
    code2 |= Simd::lookup4BitKeyValues(codeIndices[i], Simd::load(codeTable[2][1])) & mask1[i];
    code2 |= Simd::lookup4BitKeyValues(codeIndices[i], Simd::load(codeTable[2][2])) & mask2[i];
    code2 |= Simd::lookup4BitKeyValues(codeIndices[i], Simd::load(codeTable[2][3])) & mask3[i];
    storeHuffmanCodes<SimdBytes>(code0[i], code1[i], code2, codes32bit + i * SimdBytes);
  }

  return 24;
}

template <int SimdBytes>
bool lookupAcHuffmanCodeSizes(const HuffmanEncoder::LookupTable& table,
  const typename Platform::Cpu::SIMD<int8_t, SimdBytes>::NativeType* indices, const int8_t* ac01,
  const typename Platform::Cpu::SIMD<int8_t, SimdBytes>::NativeType* zeroes,
  int8_t* codeSizes, int8_t* codeIndices, int8_t* maskedac);

template <int SimdBytes>
int lookupAcHuffmanCodes(const HuffmanEncoder::LookupTable& table, 
  const typename Platform::Cpu::SIMD<int8_t, SimdBytes>::NativeType* indices, const int8_t* ac01,
  const typename Platform::Cpu::SIMD<int8_t, SimdBytes>::NativeType* zeroes,
  int8_t* codeSizes, uint8_t* codes8bit, uint16_t* codes16bit, uint32_t* codes32bit,
  int8_t* codeIndices, int8_t* maskedac);

template <int SimdBytes>
int lookupLowAcHuffmanCodes(const HuffmanEncoder::LookupTable& table,
  const typename Platform::Cpu::SIMD<int8_t, SimdBytes>::NativeType* indices, const int8_t* ac,
  const typename Platform::Cpu::SIMD<int8_t, SimdBytes>::NativeType* zeroes,
  int8_t* codeSizes, uint8_t* codes8bit, uint16_t* codes16bit, uint32_t* codes32bit,
  int8_t* codeIndices, int8_t* maskedac);

template<int SimdBytes>
static int lookupAcHuffmanCodes(const HuffmanEncoder::LookupTable& table, typename Platform::Cpu::SIMD<int8_t, SimdBytes>::Type indices,
  typename Platform::Cpu::SIMD<int8_t, SimdBytes>::Type ac0, typename Platform::Cpu::SIMD<int8_t, SimdBytes>::Type zeroes,
  int8_t* codeSizes, uint8_t* codes8bit, uint16_t* codes16bit, uint32_t* codes32bit, int8_t* codeIndices, int8_t* maskedac)
{
  typedef Platform::Cpu::SIMD<int8_t, SimdBytes> Simd;
  typedef typename Simd::Type SimdType;
  typedef typename Simd::NativeType SimdNativeType;

//  zeroes &= (zeroes > Simd::populate(-1)).mask();
  SimdNativeType ac = Simd::lookup4BitKeyValues(indices, ac0);
  SimdType mask, acbits = lookupAcBitsAndMask<SimdBytes>(ac, mask, Simd::populate((int8_t)0xf0));
  ac = SimdType{ac} & mask;
  if ((acbits < Simd::populate(4)).allTrue())
  {
    SimdNativeType codeIndices = acbits | (zeroes << 2);
    return lookupAcHuffmanCodes<SimdBytes, 1>(&codeIndices, &ac, table.m_lowQCodeSize, table.m_lowQCode, codeSizes, codes8bit, codes16bit, codes32bit);
  }

  if ((zeroes < Simd::populate(8)).allTrue())
  {
    SimdNativeType codeIndices = acbits | (zeroes << 3);
    return lookupAcHuffmanCodes<SimdBytes, 1>(&codeIndices, &ac, table.m_highQCodeSize, table.m_highQCode, codeSizes, codes8bit, codes16bit, codes32bit);
  }

  Simd::store(maskedac, ac);
  (acbits | (zeroes << 4)).store(codeIndices);
  return 0;
}
#endif

template <typename CodeType>
FORCE_INLINE void putAcCodes(const HuffmanEncoder::LookupTable& table, const CodeType* codes, const int8_t* codeSizes, int count, RegisterBitsBuffer<true>& bitsBuffer, bool haveTrailingZeroes = true)
{
  int i = 0;
  for (; i + 3 < count; i += 4)
  {
    int64_t code01 = ((int64_t)codes[i] << codeSizes[i + 1]) | codes[i + 1];
    int64_t code23 = ((int64_t)codes[i + 2] << codeSizes[i + 3]) | codes[i + 3];
    int len23 = codeSizes[i + 2] + codeSizes[i + 3];

    bitsBuffer.putBits((code01 << len23) | code23, len23 + codeSizes[i] + codeSizes[i + 1]);
  }
  for (; i + 1 < count; i += 2)
    bitsBuffer.putBits(((int64_t)codes[i] << codeSizes[i + 1]) | codes[i + 1], codeSizes[i] + codeSizes[i + 1]);
  if (i < count)
    bitsBuffer.putBits(codes[i], codeSizes[i]);
  if (haveTrailingZeroes)
    bitsBuffer.putBits(table.getCode(0), table.getSize(0));
}

template <int SimdBytes, int SimdWordCount, typename CodeType>
FORCE_INLINE void putAcCodes(const HuffmanEncoder::LookupTable& table, const CodeType* codes, const int8_t* codeSizes, int count,
  const typename Platform::Cpu::SIMD<int8_t, SimdBytes>::NativeType* runZeroes, RegisterBitsBuffer<true>& bitsBuffer, bool noLongRuns)
{
  if (noLongRuns)
    return putAcCodes<CodeType>(table, codes, codeSizes, count, bitsBuffer, false);

  alignas(SimdBytes) int8_t zeroes[SimdBytes * SimdWordCount];
  for (int i = 0; i < SimdWordCount; i++)
    Platform::Cpu::SIMD<int8_t, SimdBytes>::store(zeroes + i * SimdBytes, runZeroes[i]);

  for (int i = 0; i < count; i++)
  {
    for (int cntZero = zeroes[i]; cntZero >= 16; cntZero -= 16)
      bitsBuffer.putBits(table.getCode(0xf0), table.getSize(0xf0));
    bitsBuffer.putBits(codes[i], codeSizes[i]);
  }
}

template <>
FORCE_INLINE void putAcCodes<uint32_t>(const HuffmanEncoder::LookupTable& table, const uint32_t* codes, const int8_t* codeSizes, int count, RegisterBitsBuffer<true>& bitsBuffer, bool haveTrailingZeroes)
{
  int i = 0;
  for (; i + 1 < count; i += 2)
    bitsBuffer.putBits(((int64_t)codes[i] << codeSizes[i + 1]) | codes[i + 1], codeSizes[i] + codeSizes[i + 1]);
  if (i < count)
    bitsBuffer.putBits(codes[i], codeSizes[i]);
  if (haveTrailingZeroes)
    bitsBuffer.putBits(table.getCode(0), table.getSize(0));
}

FORCE_INLINE void putMaskedAcCodes(const HuffmanEncoder::LookupTable& acTable, const uint8_t* codeIndices, const uint8_t* maskedAc, int count, RegisterBitsBuffer<true>& bitsBuffer)
{
  int i = 0;
  for (; i + 1 < count; i += 2)
  {
    AcCode acCode0 = getMaskedAcHuffmanCode(acTable, maskedAc[i], codeIndices[i]);
    AcCode acCode1 = getMaskedAcHuffmanCode(acTable, maskedAc[i + 1], codeIndices[i + 1]);
    bitsBuffer.putBits(((int64_t)acCode0.code << acCode1.size) | acCode1.code, acCode0.size + acCode1.size);
  }
  if (i < count)
  {
    AcCode acCode = getMaskedAcHuffmanCode(acTable, maskedAc[i], codeIndices[i]);
    bitsBuffer.putBits(acCode.code, acCode.size);
  }
}

template <int SimdBytes, int SimdWordCount>
FORCE_INLINE void putMaskedAcCodes(const HuffmanEncoder::LookupTable& acTable, const uint8_t* codeIndices, const uint8_t* maskedAc, int count,
  const typename Platform::Cpu::SIMD<int8_t, SimdBytes>::NativeType* runZeroes, RegisterBitsBuffer<true>& bitsBuffer)
{
  alignas(SimdBytes) int8_t zeroes[SimdBytes*SimdWordCount];
  for (int i = 0; i < SimdWordCount; i++)
    Platform::Cpu::SIMD<int8_t, SimdBytes>::store(zeroes + i * SimdBytes, runZeroes[i]);

  for (int i = 0; i < count; i++)
  {
    AcCode acCode = getMaskedAcHuffmanCode(acTable, maskedAc[i], codeIndices[i]);
    for (int cntZero = zeroes[i]; cntZero >= 16; cntZero -= 16)
      bitsBuffer.putBits(acTable.getCode(0xf0), acTable.getSize(0xf0));
    bitsBuffer.putBits(acCode.code, acCode.size);
  }
}

template <int SimdBytes, typename CodeType, typename SimdType>
void checkCodes(const HuffmanEncoder::LookupTable& acTable, const int8_t* ac8bit, const int8_t* codeSizes, const CodeType* codes, int runCount, SimdType* indices, SimdType* runZeroes)
{
#if 1 && defined(_DEBUG)
  alignas(SimdBytes) int8_t zeroes[32], ind[32];
  for (int i = 0; i < 32/SimdBytes; i++)
  {
    Platform::Cpu::SIMD<int8_t, SimdBytes>::store(ind + i * SimdBytes, indices[i]);
    Platform::Cpu::SIMD<int8_t, SimdBytes>::store(zeroes + i * SimdBytes, runZeroes[i]);
  }
  for (int i = 0; i < runCount; i++)
  {
    AcCode acCode = getAcHuffmanCode(acTable, ac8bit[ind[i]], zeroes[i]);
    assert(acCode.size == codeSizes[i] && acCode.code == codes[i]);
  }
#else
  (void)acTable; (void)ac8bit; (void)codeSizes; (void)codes; (void)runCount; (void)indices; (void)runZeroes;
#endif
}

template <int SimdLength, HuffmanEncoder::Quality quality>
int64_t HuffmanEncoder::encodeBlocks(const int16_t* block, const int* mcuComponents, int mcuBlockCount,
  const HuffmanEncoder* componentEncoders, const int* componentEncoderIndices, int* componentDc, int mcuCount,
  uint64_t* output, int64_t outputOffset, int64_t outputSizeInItems)
{
  (void)(outputSizeInItems); // TODO: check
  RegisterBitsBuffer<true> bitsBuffer(output, outputOffset);

  for (int mcuIndex = 0; mcuIndex < mcuCount; mcuIndex++)
  {
    for (int blockIndex = 0; blockIndex < mcuBlockCount; blockIndex++, block += Dct::BlockSize2)
    {
      int component = mcuComponents[blockIndex];
      const HuffmanEncoder& encoder = componentEncoders[componentEncoderIndices[component]];
      const LookupTable& dcTable = encoder.m_dcTable;
      const LookupTable& acTable = encoder.m_acTable;

      /* Encode the DC coefficient difference per section F.1.2.1 */
      int dc = block[0] - componentDc[component];
      componentDc[component] = block[0];
      dc += (dc >> (8 * sizeof(int32_t) - 1));
      uint8_t nbits = bitCountTable.valueBits(dc);

      bitsBuffer.putCode(dc, nbits, dcTable, nbits);

      /* Encode the AC coefficients per section F.1.2.2 */

      constexpr int simdBytes = SimdLength * 2;
      alignas(32) int8_t ac8bit[64];
      uint64_t mask = extract8BitAc<simdBytes>(block, ac8bit);
      if (!mask)
      {
        bitsBuffer.putBits(acTable.getCode(0), acTable.getSize(0));
        continue;
      }
      if (quality == Low && mask != 0xffffffffffffffffull)
      {
        int currRun = -1;
        for (; mask;) // 7/13/20/53 runs average for 75/90/95/100% quality respectively
        {
          int runLength = Platform::Cpu::leastSignificantSetBit<uint64_t>(mask) + 1;
          mask >>= runLength;
          currRun += runLength;
          AcCode acCode = getAcHuffmanCode(acTable, ac8bit[currRun], (runLength - 1) & 0xf);
          for (int cntZero = runLength - 1; cntZero >= 16; cntZero -= 16)
            bitsBuffer.putBits(acTable.getCode(0xf0), acTable.getSize(0xf0));
          bitsBuffer.putBits(acCode.code, acCode.size);
        }
        if (currRun < 62)
          bitsBuffer.putBits(acTable.getCode(0), acTable.getSize(0));
        continue;
      }

      if (mask < 0x100000000ull && SimdLength > 1)
      {
        typedef Platform::Cpu::SIMD<int8_t, simdBytes> Simd;
        typedef typename Simd::Type SimdType;
        alignas(simdBytes) int8_t acIndices[32 + runsLookupTable7Bit.DstBufferPadding] = {};
        alignas(simdBytes) uint8_t maskedAc[32];
        alignas(simdBytes) uint8_t codeIndices[32];
        int runCount = runsLookupTable7Bit.getMaskAcIndices(mask, acIndices);
#if 0
        if (mask < 0x10000ull && quality == Medium)
        {
          alignas(simdBytes) int8_t codeSizes[32];
          alignas(simdBytes) uint8_t codes8Bit[32];
          alignas(simdBytes) uint16_t codes16Bit[32];
          alignas(simdBytes) uint32_t codes32Bit[32];
          SimdType indices = Simd::load(acIndices);
          SimdType runZeroes = indices - Simd::template shiftItemsLeft<1, -1>(indices) - Simd::populate(1);
          int codeBits = lookupAcHuffmanCodes<simdBytes>(acTable, indices, Simd::load(ac8bit), runZeroes, codeSizes, codes8Bit, codes16Bit, codes32Bit, codeIndices, maskedAc);
          if (codeBits == 8)
          {
            checkCodes<simdBytes>(acTable, ac8bit, codeSizes, codes8Bit, runCount, &indices, &runZeroes);
            putAcCodes(acTable, codes8Bit, codeSizes, runCount, bitsBuffer);
            continue;
          }
          if (codeBits == 16)
          {
            checkCodes<simdBytes>(acTable, ac8bit, codeSizes, codes16Bit, runCount, &indices, &runZeroes);
            putAcCodes(acTable, codes16Bit, codeSizes, runCount, bitsBuffer);
            continue;
          }
          if (codeBits >= 16)
          {
            checkCodes<simdBytes>(acTable, ac8bit, codeSizes, codes32Bit, runCount, &indices, &runZeroes);
            putAcCodes(acTable, codes32Bit, codeSizes, runCount, bitsBuffer);
            continue;
          }
        }
        else
#endif
        {
          constexpr int simdWordCount = 32 / simdBytes;
          typename Simd::NativeType indices[simdWordCount], runZeroes[simdWordCount];
          bool noLongRuns = true;
          for (int i = 0; i < simdWordCount; i++)
          {
            indices[i] = Simd::load(acIndices + i * simdBytes);
            runZeroes[i] = SimdType{indices[i]} - (i == 0 ? Simd::template shiftItemsLeft<1, -1>(indices[i]) : Simd::template shiftItemsLeft<1>(indices[i], indices[i - 1])) - Simd::populate(1);
            noLongRuns = noLongRuns && (SimdType{runZeroes[i]} < Simd::populate(16)).allTrue();
          }

          if (noLongRuns)
          {
#if 1
            lookupAcCodeIndices<simdBytes, 0, 31>(indices[0], ac8bit, runZeroes[0], codeIndices, maskedAc);
            if (simdBytes < 32)
              lookupAcCodeIndices<simdBytes, simdBytes, 31>(indices[1], ac8bit, runZeroes[1], codeIndices + simdBytes, maskedAc + simdBytes);
#elif 1
            alignas(simdBytes) int8_t codeSizes[32];
            bool fitTo64Bit = lookupAcHuffmanCodeSizes<simdBytes>(acTable, indices, ac8bit, runZeroes, codeSizes, codeIndices, maskedAc);

            int i = 0;
            if (fitTo64Bit)
            {
              for (; i + 3 < runCount; i += 4)
              {
                int64_t acCode0 = acTable.getCode((uint8_t)codeIndices[i]) | (uint8_t)maskedAc[i];
                int64_t acCode1 = acTable.getCode((uint8_t)codeIndices[i+1]) | (uint8_t)maskedAc[i+1];
                int64_t acCode2 = acTable.getCode((uint8_t)codeIndices[i+2]) | (uint8_t)maskedAc[i+2];
                int64_t acCode3 = acTable.getCode((uint8_t)codeIndices[i+3]) | (uint8_t)maskedAc[i+3];
                int64_t code01 = (acCode0 << codeSizes[i + 1]) | acCode1;
                int64_t code23 = (acCode2 << codeSizes[i + 3]) | acCode3;
                int len23 = codeSizes[i + 2] + codeSizes[i + 3];

                bitsBuffer.putBits((code01 << len23) | code23, len23 + codeSizes[i] + codeSizes[i + 1]);
              }
            }
            for (; i + 1 < runCount; i += 2)
            {
              assert(codeSizes[i] == acTable.getSize((uint8_t)codeIndices[i]));
              assert(codeSizes[i+1] == acTable.getSize((uint8_t)codeIndices[i+1]));
              AcCode acCode0 = {acTable.getCode((uint8_t)codeIndices[i]) | (uint8_t)maskedAc[i], codeSizes[i]};
              AcCode acCode1 = {acTable.getCode((uint8_t)codeIndices[i+1]) | (uint8_t)maskedAc[i+1], codeSizes[i+1]};
              bitsBuffer.putBits(((int64_t)acCode0.code << acCode1.size) | acCode1.code, acCode0.size + acCode1.size);
            }
            if (i < runCount)
            {
              assert(codeSizes[i] == acTable.getSize((uint8_t)codeIndices[i]));
              AcCode acCode = {acTable.getCode((uint8_t)codeIndices[i]) | (uint8_t)maskedAc[i], codeSizes[i]};
              bitsBuffer.putBits(acCode.code, acCode.size);
            }
            bitsBuffer.putBits(acTable.getCode(0), acTable.getSize(0));
            continue;
#else
            alignas(simdBytes) int8_t codeSizes[32];
            alignas(simdBytes) uint8_t codes8Bit[32];
            alignas(simdBytes) uint16_t codes16Bit[32];
            alignas(simdBytes) uint32_t codes32Bit[32];
            int codeBits = lookupAcHuffmanCodes<simdBytes>(acTable, indices, ac8bit, runZeroes, codeSizes, codes8Bit, codes16Bit, codes32Bit, codeIndices, maskedAc);
            if (codeBits == 8)
            {
              checkCodes<simdBytes>(acTable, ac8bit, codeSizes, codes8Bit, runCount, indices, runZeroes);
              putAcCodes(acTable, codes8Bit, codeSizes, runCount, bitsBuffer);
              continue;
            }
            if (codeBits == 16)
            {
              checkCodes<simdBytes>(acTable, ac8bit, codeSizes, codes16Bit, runCount, indices, runZeroes);
              putAcCodes(acTable, codes16Bit, codeSizes, runCount, bitsBuffer);
              continue;
            }
            if (codeBits >= 16)
            {
              checkCodes<simdBytes>(acTable, ac8bit, codeSizes, codes32Bit, runCount, indices, runZeroes);
              putAcCodes(acTable, codes32Bit, codeSizes, runCount, bitsBuffer);
              continue;
            }
#endif
          }
          else
          {
            lookupAcCodeIndices<simdBytes, 0, 31>(indices[0], ac8bit, runZeroes[0], codeIndices, maskedAc);
            if (simdWordCount > 1)
              lookupAcCodeIndices<simdBytes, simdBytes, 31>(indices[1], ac8bit, runZeroes[1], codeIndices + simdBytes, maskedAc + simdBytes);

            putMaskedAcCodes<simdBytes, simdWordCount>(acTable, codeIndices, maskedAc, runCount, runZeroes, bitsBuffer);
            bitsBuffer.putBits(acTable.getCode(0), acTable.getSize(0));
            continue;
          }
        }

        putMaskedAcCodes(acTable, codeIndices, maskedAc, runCount, bitsBuffer);
        bitsBuffer.putBits(acTable.getCode(0), acTable.getSize(0));
        continue;
      }
      if (mask != 0xffffffffffffffffull && SimdLength > 1)
      {
        typedef Platform::Cpu::SIMD<int8_t, simdBytes> Simd;
        typedef typename Simd::Type SimdType;
        alignas(simdBytes) int8_t acIndices[64 + runsLookupTable11Bit.DstBufferPadding] = {};
        alignas(simdBytes) uint8_t codeIndices[64], maskedAc[64];
        int runCount = runsLookupTable11Bit.getMaskAcIndices(mask, acIndices);
        SimdType unit = Simd::populate(1), trh = Simd::populate(16);

        constexpr int simdWordCount = 64 / simdBytes;
        typename Simd::NativeType indices[simdWordCount], runZeroes[simdWordCount];
        bool noLongRuns = true;
        for (int i = 0; i < simdWordCount / 2; i++)
        {
          indices[i] = Simd::load(acIndices + i * simdBytes);
          runZeroes[i] = SimdType{indices[i]} - (i == 0 ? Simd::shiftItemsLeft<1, -1>(indices[i]) : Simd::shiftItemsLeft<1>(indices[i], indices[i - 1])) - unit;
          noLongRuns = noLongRuns && (SimdType{runZeroes[i]} < trh).allTrue();
        }

#if 1
        lookupAcCodeIndices<simdBytes, 0, 63>(indices[0], ac8bit, runZeroes[0], codeIndices, maskedAc);
        if (simdBytes < 32)
          lookupAcCodeIndices<simdBytes, simdBytes, 63>(indices[1], ac8bit, runZeroes[1], codeIndices + simdBytes, maskedAc + simdBytes);
#else
        alignas(simdBytes) int8_t codeSizes[32];
        alignas(simdBytes) uint8_t codes8Bit[32];
        alignas(simdBytes) uint16_t codes16Bit[32];
        alignas(simdBytes) uint32_t codes32Bit[32];
        int codeBits = lookupLowAcHuffmanCodes<simdBytes>(acTable, indices, ac8bit, runZeroes, codeSizes, codes8Bit, codes16Bit, codes32Bit, codeIndices, maskedAc);
/*
        if (codeBits == 8)
        {
          checkCodes<simdBytes>(acTable, ac8bit, codeSizes, codes8Bit, std::min(runCount, 32), indices, runZeroes);
          putAcCodes<simdBytes, simdWordCount / 2>(acTable, codes8Bit, codeSizes, std::min(runCount, 32), runZeroes, bitsBuffer, noLongRuns);
        } else
*/
        if (codeBits == 16)
        {
          checkCodes<simdBytes>(acTable, ac8bit, codeSizes, codes16Bit, std::min(runCount, 32), indices, runZeroes);
          putAcCodes<simdBytes, simdWordCount / 2>(acTable, codes16Bit, codeSizes, std::min(runCount, 32), runZeroes, bitsBuffer, noLongRuns);
        }
        else if (codeBits > 16)
        {
          checkCodes<simdBytes>(acTable, ac8bit, codeSizes, codes32Bit, std::min(runCount, 32), indices, runZeroes);
          putAcCodes<simdBytes, simdWordCount / 2>(acTable, codes32Bit, codeSizes, std::min(runCount, 32), runZeroes, bitsBuffer, noLongRuns);
        }
        else
        {
          if (noLongRuns)
            putMaskedAcCodes(acTable, codeIndices, maskedAc, std::min(runCount, 32), bitsBuffer);
          else
            putMaskedAcCodes<simdBytes, simdWordCount / 2>(acTable, codeIndices, maskedAc, std::min(runCount, 32), runZeroes, bitsBuffer);
        }
#if 0 && defined(_DEBUG)
        alignas(simdBytes) int8_t zeroes[64], ind[64];
        for (int i = 0; i < simdWordCount; i++)
        {
          Simd::store(ind + i * simdBytes, indices[i]);
          Simd::store(zeroes + i * simdBytes, runZeroes[i]);
        }
        for (int i = 0; i < runCount; i++)
        {
          uint8_t acbits = bitCountTable.valueBits(ac8bit[ind[i]]);
          assert((uint8_t)codeIndices[i] == acbits + 16 * (uint8_t)zeroes[i]);
          assert(maskedAc[i] == (ac8bit[ind[i]] & acMask(acbits)));
        }
#endif
#endif

        if (runCount > 32)
        {
//          noLongRuns = true;
          for (int i = simdWordCount / 2; i < simdWordCount; i++)
          {
            indices[i] = Simd::load(acIndices + i * simdBytes);
            runZeroes[i] = SimdType{indices[i]} - Simd::shiftItemsLeft<1>(indices[i], indices[i - 1]) - unit;
            noLongRuns = noLongRuns && (SimdType{runZeroes[i]} < trh).allTrue();
          }
          constexpr int w = simdWordCount / 2;
          lookupAcCodeIndices<simdBytes, 32, 63>(indices[w], ac8bit, runZeroes[w], codeIndices + 32, maskedAc + 32);
          if (simdBytes < 32)
            lookupAcCodeIndices<simdBytes, 32 + simdBytes, 63>(indices[w+1], ac8bit, runZeroes[w+1], codeIndices + 32 + simdBytes, maskedAc + 32 + simdBytes);
/*
          if (noLongRuns)
            putMaskedAcCodes(acTable, codeIndices + 32, maskedAc + 32, runCount - 32, bitsBuffer);
          else
            putMaskedAcCodes<simdBytes, simdWordCount / 2>(acTable, codeIndices + 32, maskedAc + 32, runCount - 32, runZeroes + simdWordCount / 2, bitsBuffer);
*/
        }

        if (noLongRuns)
          putMaskedAcCodes(acTable, codeIndices, maskedAc, runCount, bitsBuffer);
        else
          putMaskedAcCodes<simdBytes, simdWordCount>(acTable, codeIndices, maskedAc, runCount, runZeroes, bitsBuffer);

        if (mask < (1ull << 62))
          bitsBuffer.putBits(acTable.getCode(0), acTable.getSize(0));
        continue;
      }

      alignas(32) int16_t ac[64];
#ifdef ZIGZAG_ORDER_AC
      mask = toZigzagOrder(block, ac);
#else
      mask = getAcMask<SimdLength>(block, ac);
#endif
#if defined(COLLECT_BLOCK_STATISITICS)
      BlockStatistics::Keys keysStatistics;
      blockStatistics.addBlock(mask);
#endif

      //      alignas(32) int16_t aclen[64];
      //      getAcBitLength(ac, aclen);
      int cntRuns = Platform::Cpu::popcnt<uint64_t>(mask);
      int8_t currRun = -1;
      //      int maxCodeSize = 0;
      AcCode acCodes[64];

      // TODO: solve msvc issue with tzcnt false output dependency and enable that branch
      if (0 && Platform::Cpu::mostSignificantSetBit<uint64_t>(mask) + 1 - cntRuns < 16)
      {
        for (int i = 0; i < cntRuns; i++) // 7 runs average for 75% quality, 53 runs average for 100% quality
        {
          int8_t runLength = Platform::Cpu::leastSignificantSetBit<uint64_t>(mask) + 1;
          mask >>= runLength;
          currRun += runLength;
          acCodes[i] = getAcHuffmanCode(acTable, ac[getAcIndex(currRun)], runLength - 1);
        }
        int i = 0;
        for (; i + 1 < cntRuns; i += 2)
          bitsBuffer.putBits(((int64_t)acCodes[i].code << acCodes[i + 1].size) | acCodes[i + 1].code, acCodes[i].size + acCodes[i + 1].size);
        if (i < cntRuns)
          bitsBuffer.putBits(acCodes[i].code, acCodes[i].size);
      }
      else
      {
        alignas(32) uint8_t runZeros[64]; // = {};
        int maxRun = 0;

        for (int i = 0; mask; i++) // 7/13/20/53 runs average for 75/90/95/100% quality respectively
        {
          int runLength = Platform::Cpu::leastSignificantSetBit<uint64_t>(mask) + 1;
          mask >>= runLength;
          currRun += runLength;
          runZeros[i] = runLength - 1;
          acCodes[i] = getAcHuffmanCode(acTable, ac[getAcIndex(currRun)], (runLength - 1) & 0xf);
//          if (acCodes[i].size > maxCodeSize)
//            maxCodeSize = acCodes[i].size;
#if defined(COLLECT_BLOCK_STATISITICS) && defined(COLLECT_KEY_STATISITICS)
          keysStatistics.update(bitCountTable.valueBits(ac[getAcIndex(currRun)]), runLength - 1);
#endif
          maxRun |= runLength - 1;
        }
#if defined(COLLECT_BLOCK_STATISITICS) && defined(COLLECT_KEY_STATISITICS)
        blockStatistics.updateKeyStatistics(keysStatistics);
#endif
//      if(!_mm256_movemask_epi8(_mm256_cmpgt_epi8(_mm256_or_si256(_mm256_load_si256((__m256i*)runZeros), _mm256_load_si256((__m256i*)runZeros + 1)), _mm256_set1_epi8(15))))
        if (maxRun < 16)
        {
          int i = 0;
#if 1
          for (; i + 1 < cntRuns; i += 2)
            bitsBuffer.putBits(((int64_t)acCodes[i].code << acCodes[i + 1].size) | acCodes[i + 1].code, acCodes[i].size + acCodes[i + 1].size);
          if (i < cntRuns)
#else
          for (; i < cntRuns; i++)
#endif
            bitsBuffer.putBits(acCodes[i].code, acCodes[i].size);
        }
        else
        {
          for (int i = 0; i < cntRuns; i++)
          {
            for (int cntZero = runZeros[i]; cntZero >= 16; cntZero -= 16)
              bitsBuffer.putBits(acTable.getCode(0xf0), acTable.getSize(0xf0));
            bitsBuffer.putBits(acCodes[i].code, acCodes[i].size);
          }
        }
      }

      /* If the last coef(s) were zero, emit an end-of-block code */
      if (currRun < 62)
        bitsBuffer.putBits(acTable.getCode(0), acTable.getSize(0));
    }
  }

  return bitsBuffer.flush();
}

}
