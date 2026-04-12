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
FORCE_INLINE static typename Platform::Cpu::SIMD<int8_t, SimdBytes>::Type lookupAcBitsAndMask(typename Platform::Cpu::SIMD<int8_t, SimdBytes>::Type ac,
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
FORCE_INLINE static typename Platform::Cpu::SIMD<int8_t, SimdBytes>::Type lookupAcBitsAndMask(typename Platform::Cpu::SIMD<int8_t, SimdBytes>::Type ac,
  int8_t* maskedac, typename Platform::Cpu::SIMD<int8_t, SimdBytes>::Type highBitMask)
{
  typename Platform::Cpu::SIMD<int8_t, SimdBytes>::Type mask, bits = lookupAcBitsAndMask<SimdBytes>(ac, mask, highBitMask);
  (ac & mask).store(maskedac);
  return bits;
}

template <int SimdBytes, int wordIndex>
FORCE_INLINE static typename Platform::Cpu::SIMD<int8_t, SimdBytes>::Type lookupAcValues(typename Platform::Cpu::SIMD<int8_t, SimdBytes>::Type indices, typename Platform::Cpu::SIMD<int8_t, SimdBytes>::Type ac)
{
  (void)indices; (void)ac;
  return Platform::Cpu::SIMD<int8_t, SimdBytes>::zero();
}

template <int SimdBytes, int minAcIndex, int maxAcIndex>
FORCE_INLINE static typename Platform::Cpu::SIMD<int8_t, SimdBytes>::Type lookupAcValues(typename Platform::Cpu::SIMD<int8_t, SimdBytes>::Type indices, const int8_t* ac)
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

template<int SimdBytes, int indexBits, bool haveUnused>
FORCE_INLINE static int lookupAcHuffmanCodeSizes(const typename Platform::Cpu::SIMD<int8_t, SimdBytes>::Type codeIndices,
  const typename Platform::Cpu::SIMD<int8_t, SimdBytes>::Type highBitsMask,
  const typename Platform::Cpu::SIMD<int8_t, SimdBytes>::Type usedMask, const int8_t (*sizeTable)[32], uint8_t* codeSizeSum2, uint8_t* codeSizesSum8)
{
  using namespace Platform::Cpu;
  typedef SIMD<int8_t, SimdBytes> Simd;
  typedef SIMD<uint16_t, SimdBytes / 2> Simd16;
  typedef SIMD<uint64_t, SimdBytes / 8> Simd64;
  typedef typename Simd::Type SimdType;
  typedef typename Simd16::Type Simd16Type;
  typedef typename Simd64::Type Simd64Type;

  SimdType highBits = codeIndices & highBitsMask;
  SimdType highBitsStep = Simd::populate(0x10);
  SimdType tableHighBits = highBitsStep; // 0x10
  SimdType sizes = Simd::lookup4BitKeyValues(codeIndices, Simd::load(sizeTable[0])) & (highBits == Simd::zero()).mask();
  if (indexBits > 4)
    sizes |= Simd::lookup4BitKeyValues(codeIndices, Simd::load(sizeTable[1])) & (highBits == tableHighBits).mask();
  if (indexBits > 5)
  {
    SimdType tableHighBits2 = tableHighBits + highBitsStep; // 0x20
    tableHighBits = tableHighBits2 + highBitsStep;          // 0x30
    sizes |= (Simd::lookup4BitKeyValues(codeIndices, Simd::load(sizeTable[2])) & (highBits == tableHighBits2).mask()) |
             (Simd::lookup4BitKeyValues(codeIndices, Simd::load(sizeTable[3])) & (highBits == tableHighBits).mask());
  }
  SimdType maxBitsPerInt64; // 64 (0x40)
  if (indexBits > 6)
  {
    SimdType tableHighBits4 = tableHighBits + highBitsStep;  // 0x40
    SimdType tableHighBits5 = tableHighBits4 + highBitsStep; // 0x50
    SimdType tableHighBits6 = tableHighBits5 + highBitsStep; // 0x60
    SimdType tableHighBits7 = tableHighBits6 + highBitsStep; // 0x70
    sizes |= (Simd::lookup4BitKeyValues(codeIndices, Simd::load(sizeTable[4])) & (highBits == tableHighBits4).mask()) |
             (Simd::lookup4BitKeyValues(codeIndices, Simd::load(sizeTable[5])) & (highBits == tableHighBits5).mask()) |
             (Simd::lookup4BitKeyValues(codeIndices, Simd::load(sizeTable[6])) & (highBits == tableHighBits6).mask()) |
             (Simd::lookup4BitKeyValues(codeIndices, Simd::load(sizeTable[7])) & (highBits == tableHighBits7).mask());
    maxBitsPerInt64 = tableHighBits4;
  }
  else
    maxBitsPerInt64 = Simd::carryUnsafeLeftShift(highBitsStep, 2);

  if (haveUnused)
    sizes &= usedMask;

  (sizes + SimdType{byteOrder == LittleEndian ? Simd16Type{sizes} >> 8 : Simd16Type{sizes} << 8}).store((int8_t*)codeSizeSum2);

  int codesPerInt64 = 2;
  SimdType sizeSum = sizes + SimdType{byteOrder == LittleEndian ? Simd64Type{sizes} >> 8 : Simd64Type{sizes} << 8};
  sizeSum += SimdType{byteOrder == LittleEndian ? Simd64Type{sizeSum} >> 16 : Simd64Type{sizeSum} << 16};
  if ((sizeSum < maxBitsPerInt64).allTrue())
    codesPerInt64 = 4;
  sizeSum += SimdType{byteOrder == LittleEndian ? Simd64Type{sizeSum} >> 32 : Simd64Type{sizeSum} << 32};
  if ((sizeSum < maxBitsPerInt64).allTrue())
    codesPerInt64 = 8;

  sizeSum.store((int8_t*)codeSizesSum8);
  return codesPerInt64;
}

template<int SimdBytes>
FORCE_INLINE static int lookupAcHuffmanCodes(const typename Platform::Cpu::SIMD<int8_t, SimdBytes>::Type codeIndices, int indexBits,
  const typename Platform::Cpu::SIMD<int8_t, SimdBytes>::Type ac, const int8_t (*sizeTable)[32], const int8_t (*codeTable)[3][32], uint8_t* codeSizes, uint32_t* codes)
{
  typedef Platform::Cpu::SIMD<int8_t, SimdBytes> Simd;
  typedef Platform::Cpu::SIMD<int64_t, SimdBytes / 8> Simd64;
  typedef typename Simd::Type SimdType;
  typedef typename Simd64::Type Simd64Type;

  SimdType highBits = codeIndices & Simd::populate((0xffu >> (8 - indexBits)) & 0xf0);
  SimdType mask = (highBits == Simd::zero()).mask();
  SimdType sizes = Simd::lookup4BitKeyValues(codeIndices, Simd::load(sizeTable[0])) & mask;
  SimdType code0 = Simd::lookup4BitKeyValues(codeIndices, Simd::load(codeTable[0][0])) & mask;
  SimdType code1 = Simd::lookup4BitKeyValues(codeIndices, Simd::load(codeTable[0][1])) & mask;
  SimdType code2 = Simd::lookup4BitKeyValues(codeIndices, Simd::load(codeTable[0][2])) & mask;
//  if (indexBits > 4)
  {
    mask = (highBits == Simd::populate(0x10)).mask();
    sizes |= Simd::lookup4BitKeyValues(codeIndices, Simd::load(sizeTable[1])) & mask;
    code0 |= Simd::lookup4BitKeyValues(codeIndices, Simd::load(codeTable[1][0])) & mask;
    code1 |= Simd::lookup4BitKeyValues(codeIndices, Simd::load(codeTable[1][1])) & mask;
    code2 |= Simd::lookup4BitKeyValues(codeIndices, Simd::load(codeTable[1][2])) & mask;
  }
//  if (indexBits > 5)
  {
    mask = (highBits == Simd::populate(0x20)).mask();
    sizes |= Simd::lookup4BitKeyValues(codeIndices, Simd::load(sizeTable[2])) & mask;
    code0 |= Simd::lookup4BitKeyValues(codeIndices, Simd::load(codeTable[2][0])) & mask;
    code1 |= Simd::lookup4BitKeyValues(codeIndices, Simd::load(codeTable[2][1])) & mask;
    code2 |= Simd::lookup4BitKeyValues(codeIndices, Simd::load(codeTable[2][2])) & mask;
    mask = (highBits == Simd::populate(0x30)).mask();
    sizes |= Simd::lookup4BitKeyValues(codeIndices, Simd::load(sizeTable[3])) & mask;
    code0 |= Simd::lookup4BitKeyValues(codeIndices, Simd::load(codeTable[3][0])) & mask;
    code1 |= Simd::lookup4BitKeyValues(codeIndices, Simd::load(codeTable[3][1])) & mask;
    code2 |= Simd::lookup4BitKeyValues(codeIndices, Simd::load(codeTable[3][2])) & mask;
  }
  if (indexBits > 6)
  {
    mask = (highBits == Simd::populate(0x40)).mask();
    sizes |= Simd::lookup4BitKeyValues(codeIndices, Simd::load(sizeTable[4])) & mask;
    code0 |= Simd::lookup4BitKeyValues(codeIndices, Simd::load(codeTable[4][0])) & mask;
    code1 |= Simd::lookup4BitKeyValues(codeIndices, Simd::load(codeTable[4][1])) & mask;
    code2 |= Simd::lookup4BitKeyValues(codeIndices, Simd::load(codeTable[4][2])) & mask;
    mask = (highBits == Simd::populate(0x50)).mask();
    sizes |= Simd::lookup4BitKeyValues(codeIndices, Simd::load(sizeTable[5])) & mask;
    code0 |= Simd::lookup4BitKeyValues(codeIndices, Simd::load(codeTable[5][0])) & mask;
    code1 |= Simd::lookup4BitKeyValues(codeIndices, Simd::load(codeTable[5][1])) & mask;
    code2 |= Simd::lookup4BitKeyValues(codeIndices, Simd::load(codeTable[5][2])) & mask;
    mask = (highBits == Simd::populate(0x60)).mask();
    sizes |= Simd::lookup4BitKeyValues(codeIndices, Simd::load(sizeTable[6])) & mask;
    code0 |= Simd::lookup4BitKeyValues(codeIndices, Simd::load(codeTable[6][0])) & mask;
    code1 |= Simd::lookup4BitKeyValues(codeIndices, Simd::load(codeTable[6][1])) & mask;
    code2 |= Simd::lookup4BitKeyValues(codeIndices, Simd::load(codeTable[6][2])) & mask;
    mask = (highBits == Simd::populate(0x70)).mask();
    sizes |= Simd::lookup4BitKeyValues(codeIndices, Simd::load(sizeTable[7])) & mask;
    code0 |= Simd::lookup4BitKeyValues(codeIndices, Simd::load(codeTable[7][0])) & mask;
    code1 |= Simd::lookup4BitKeyValues(codeIndices, Simd::load(codeTable[7][1])) & mask;
    code2 |= Simd::lookup4BitKeyValues(codeIndices, Simd::load(codeTable[7][2])) & mask;
  }

  sizes.store((int8_t*)codeSizes);
  storeHuffmanCodes<SimdBytes>(code0 | ac, code1, code2, codes);

  int codesPerInt64 = 2;
  SimdType sizeSum = sizes + SimdType{Simd64Type{sizes} << 8};
  sizeSum += SimdType{Simd64Type{sizeSum} << 16};
  if ((sizeSum < Simd::populate(64)).allTrue())
    codesPerInt64 = 4;
  sizeSum += SimdType{Simd64Type{sizeSum} << 32};
  if ((sizeSum < Simd::populate(64)).allTrue())
    codesPerInt64 = 8;

  return codesPerInt64;
}
#endif

template<int SimdBytes, int minAcIndex, int maxAcIndex, bool haveUnused>
FORCE_INLINE static int lookupAcHuffmanCodeSizes(const HuffmanEncoder::LookupTable& table, typename Platform::Cpu::SIMD<int8_t, SimdBytes>::Type indices, int count,
  const int8_t* ac, typename Platform::Cpu::SIMD<int8_t, SimdBytes>::Type zeroes, uint8_t* codeIndices, uint8_t* maskedac, uint8_t* codeSizeSum2, uint8_t* codeSizeSum8)
{
  typedef Platform::Cpu::SIMD<int8_t, SimdBytes> Simd;
  typedef typename Simd::Type SimdType;

  SimdType lowBitsMask = Simd::populate(0x0f);
  SimdType highBitsMask = Simd::carryUnsafeLeftShift(lowBitsMask, 4); // 0xf0
  zeroes &= lowBitsMask;
  SimdType aci = lookupAcValues<SimdBytes, minAcIndex, maxAcIndex>(indices, ac);
  SimdType mask, bits = lookupAcBitsAndMask<SimdBytes>(aci, mask, highBitsMask);
  SimdType usedMask;
  if (haveUnused)
  {
    usedMask = (Simd::counter() < Simd::populate(count)).mask(); // TODO: load from lookup table: usedMask = usedMaskTable[count > SimdBytes ? SimdBytes : count]
    zeroes &= usedMask;
    bits &= usedMask;
    aci &= usedMask;
  }

  (aci & mask).store((int8_t*)maskedac);
  (bits | Simd::carryUnsafeLeftShift(zeroes, 4)).store((int8_t*)codeIndices);
/*
  bits -= Simd::populate(1);
  if (haveUnused)
    bits &= usedMask;

  int bitsBits = (bits < Simd::populate(4)).allTrue() ? 2 : 3;
  int zeroesBits = 4;
  if ((zeroes < Simd::populate(8)).allTrue())
    zeroesBits = 3;
//  if ((zeroes < Simd::populate(4)).allTrue())
//    zeroesBits = 2;

  const int8_t (*sizeTable)[32] = bitsBits < 3 ? table.m_lowQCodeSize : table.m_highQCodeSize;

  if (bitsBits + zeroesBits <= 5)
    return lookupAcHuffmanCodeSizes<SimdBytes, 5, haveUnused>(bits | Simd::carryUnsafeLeftShift(zeroes, bitsBits), highBitsMask, usedMask, sizeTable, codeSizeSum2, codeSizeSum8);
  else if (bitsBits + zeroesBits <= 6)
    return lookupAcHuffmanCodeSizes<SimdBytes, 6, haveUnused>(bits | Simd::carryUnsafeLeftShift(zeroes, bitsBits), highBitsMask, usedMask, sizeTable, codeSizeSum2, codeSizeSum8);
  else*/
    return lookupAcHuffmanCodeSizes<SimdBytes, 7, haveUnused>(bits | Simd::carryUnsafeLeftShift(zeroes, 3), highBitsMask, usedMask, table.m_highQCodeSize, codeSizeSum2, codeSizeSum8);
}

template<int SimdBytes, int minAcIndex, int maxAcIndex>
static int lookupAcHuffmanCodes(const HuffmanEncoder::LookupTable& table, typename Platform::Cpu::SIMD<int8_t, SimdBytes>::Type indices,
  const int8_t* ac, typename Platform::Cpu::SIMD<int8_t, SimdBytes>::Type zeroes, uint8_t* codeSizes, uint32_t* codes)
{
  typedef Platform::Cpu::SIMD<int8_t, SimdBytes> Simd;
  typedef typename Simd::Type SimdType;

  SimdType aci = lookupAcValues<SimdBytes, minAcIndex, maxAcIndex>(indices, ac);
  SimdType mask, bits = lookupAcBitsAndMask<SimdBytes>(aci, mask, Simd::populate((int8_t)0xf0));
  zeroes &= (zeroes > Simd::populate(-1)).mask() & Simd::populate(0x0f);

  bool lowQTables = (bits < Simd::populate(4)).allTrue();
  bool shortZeroRuns = (zeroes < Simd::populate(8)).allTrue();
  const int8_t (*sizeTable)[32] = lowQTables ? table.m_lowQCodeSize : table.m_highQCodeSize;
  const int8_t (*codeTable)[3][32] = lowQTables ? table.m_lowQCode : table.m_highQCode;
  int indexBits = lowQTables || shortZeroRuns ? 6 : 7;

  return lookupAcHuffmanCodes<SimdBytes>(bits | (zeroes << (lowQTables ? 2 : 3)), indexBits, aci & mask, sizeTable, codeTable, codeSizes, codes);
}

static FORCE_INLINE void putEndOfBlockCode(const HuffmanEncoder::LookupTable& acTable, RegisterBitsBuffer<true>& bitsBuffer)
{
  bitsBuffer.putBits(acTable.m_endOfBlockCode, acTable.m_endOfBlockCodeSize);
}

template <int codesPerWord>
FORCE_INLINE void put32AcCode(const uint32_t* codes, const uint8_t* codeSizes, RegisterBitsBuffer<true>& bitsBuffer)
{
  static_assert(codesPerWord > 1 && codesPerWord % 2 == 0, "invalid codesPerWord value");
  for(int i = 0; i < 32; i += codesPerWord)
  {
    int64_t w = ((int64_t)codes[i] << codeSizes[i + 1]) | codes[i + 1];
    int bits = codeSizes[i] + codeSizes[i + 1];

    for(int j = 2; j < codesPerWord; j += 2)
    {
      int bitsj = codeSizes[i + j] + codeSizes[i + j + 1];
      w = (w << bitsj) | (((int64_t)codes[i + j] << codeSizes[i + j + 1]) | codes[i + j + 1]);
      bits += bitsj;
    }
    assert(bits < 64);
    bitsBuffer.putBits(w, bits);
  }
}

FORCE_INLINE void putAcCodes(const HuffmanEncoder::LookupTable& table, const uint32_t* codes, const uint8_t* codeSizes, int count, RegisterBitsBuffer<true>& bitsBuffer, bool haveTrailingZeroes)
{
  int i = 0;
  for (; i + 1 < count; i += 2)
    bitsBuffer.putBits(((int64_t)codes[i] << codeSizes[i + 1]) | codes[i + 1], codeSizes[i] + codeSizes[i + 1]);
  if (i < count)
    bitsBuffer.putBits(codes[i], codeSizes[i]);
  if (haveTrailingZeroes)
    putEndOfBlockCode(table, bitsBuffer);
}

template <int SimdBytes>
FORCE_INLINE void putAcCodes(const HuffmanEncoder::LookupTable& table, const uint32_t* codes, const uint8_t* codeSizes, int count,
  typename Platform::Cpu::SIMD<int8_t, SimdBytes>::Type runZeroes, RegisterBitsBuffer<true>& bitsBuffer, bool noLongRuns)
{
  if (noLongRuns)
    return putAcCodes(table, codes, codeSizes, count, bitsBuffer, false);

  alignas(SimdBytes) int8_t zeroes[SimdBytes];
  Platform::Cpu::SIMD<int8_t, SimdBytes>::store(zeroes, runZeroes);

  for (int i = 0; i < count; i++)
  {
    for (int cntZero = zeroes[i]; cntZero >= 16; cntZero -= 16)
      bitsBuffer.putBits(table.getCode(0xf0), table.getSize(0xf0));
    bitsBuffer.putBits(codes[i], codeSizes[i]);
  }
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

FORCE_INLINE void putMaskedAcCodes(const HuffmanEncoder::LookupTable& acTable, const uint8_t* codeIndices, const uint8_t* maskedAc, int count, const int8_t* zeroes, RegisterBitsBuffer<true>& bitsBuffer)
{
  for (int i = 0; i < count; i++)
  {
    AcCode acCode = getMaskedAcHuffmanCode(acTable, maskedAc[i], codeIndices[i]);
    for (int cntZero = zeroes[i]; cntZero >= 16; cntZero -= 16)
      bitsBuffer.putBits(acTable.getCode(0xf0), acTable.getSize(0xf0));
    bitsBuffer.putBits(acCode.code, acCode.size);
  }
}

template <int codesPerWord>
static FORCE_INLINE void putAcCodes(const HuffmanEncoder::LookupTable& acTable, const uint8_t* codeIndices, const uint8_t* maskedAc, const uint8_t* sizeSum, RegisterBitsBuffer<true>& bitsBuffer)
{
  AcCode acCode0 = getMaskedAcHuffmanCode(acTable, maskedAc[0], codeIndices[0]);
  AcCode acCode1 = getMaskedAcHuffmanCode(acTable, maskedAc[1], codeIndices[1]);
  assert(sizeSum[0] == acCode0.size + acCode1.size && sizeSum[1] == acCode1.size);
  int64_t w = ((int64_t)acCode0.code << sizeSum[1]) | acCode1.code;
  int bits = sizeSum[0];

  if (codesPerWord > 2)
  {
    constexpr int j = 2;
    AcCode acCode0 = getMaskedAcHuffmanCode(acTable, maskedAc[j], codeIndices[j]);
    AcCode acCode1 = getMaskedAcHuffmanCode(acTable, maskedAc[j + 1], codeIndices[j + 1]);
    assert(sizeSum[j] == acCode0.size + acCode1.size && sizeSum[j + 1] == acCode1.size);
    int bitsj = sizeSum[j];
    w = (w << bitsj) | (((int64_t)acCode0.code << sizeSum[j + 1]) | acCode1.code);
    bits += bitsj;
  }
  assert(bits < 64);
  bitsBuffer.putBits(w, bits);
}

template <int codesPerWord, int count>
FORCE_INLINE void putMaskedAcCodes(const HuffmanEncoder::LookupTable& acTable, const uint8_t* codeIndices, const uint8_t* maskedAc, const uint8_t* sizeSum, RegisterBitsBuffer<true>& bitsBuffer)
{
  static_assert(codesPerWord > 1 && codesPerWord <= 8 && codesPerWord % 2 == 0, "invalid codesPerWord value");
  for (int i = 0; i < count; i += codesPerWord)
    putAcCodes<codesPerWord>(acTable, codeIndices + i, maskedAc + i, sizeSum + i, bitsBuffer);
}

template <int codesPerWord>
FORCE_INLINE void putMaskedAcCodes(const HuffmanEncoder::LookupTable& acTable, int count, const uint8_t* codeIndices, const uint8_t* maskedAc, const uint8_t* sizeSum, RegisterBitsBuffer<true>& bitsBuffer)
{
  for (int i = 0; i < count; i += codesPerWord)
    putAcCodes<codesPerWord>(acTable, codeIndices + i, maskedAc + i, sizeSum + i, bitsBuffer);
}

static FORCE_INLINE void put8AcCodes(const HuffmanEncoder::LookupTable& acTable, const uint8_t* codeIndices, const uint8_t* maskedAc, const uint8_t* sizeSum, RegisterBitsBuffer<true>& bitsBuffer)
{
  int64_t w =
    ((int64_t)(acTable.getCode(codeIndices[0]) | maskedAc[0]) << sizeSum[1]) |
    ((int64_t)(acTable.getCode(codeIndices[1]) | maskedAc[1]) << sizeSum[2]) |
    ((int64_t)(acTable.getCode(codeIndices[2]) | maskedAc[2]) << sizeSum[3]) |
    ((int64_t)(acTable.getCode(codeIndices[3]) | maskedAc[3]) << sizeSum[4]) |
    ((int64_t)(acTable.getCode(codeIndices[4]) | maskedAc[4]) << sizeSum[5]) |
    ((int64_t)(acTable.getCode(codeIndices[5]) | maskedAc[5]) << sizeSum[6]) |
    ((int64_t)(acTable.getCode(codeIndices[6]) | maskedAc[6]) << sizeSum[7]) |
    (acTable.getCode(codeIndices[7]) | maskedAc[7]);
  assert((uint64_t)w < (1ull << sizeSum[0]));
  bitsBuffer.putBits(w, sizeSum[0]);
}

template <>
FORCE_INLINE void putMaskedAcCodes<8, 16>(const HuffmanEncoder::LookupTable& acTable, const uint8_t* codeIndices, const uint8_t* maskedAc, const uint8_t* sizeSum, RegisterBitsBuffer<true>& bitsBuffer)
{
  for (int i = 0; i < 16; i += 8)
    put8AcCodes(acTable, codeIndices + i, maskedAc + i, sizeSum + i, bitsBuffer);
}

template <>
FORCE_INLINE void putMaskedAcCodes<8, 32>(const HuffmanEncoder::LookupTable& acTable, const uint8_t* codeIndices, const uint8_t* maskedAc, const uint8_t* sizeSum, RegisterBitsBuffer<true>& bitsBuffer)
{
  for (int i = 0; i < 32; i += 8)
    put8AcCodes(acTable, codeIndices + i, maskedAc + i, sizeSum + i, bitsBuffer);
}

template <>
FORCE_INLINE void putMaskedAcCodes<8>(const HuffmanEncoder::LookupTable& acTable, int count, const uint8_t* codeIndices, const uint8_t* maskedAc, const uint8_t* sizeSum, RegisterBitsBuffer<true>& bitsBuffer)
{
  for (int i = 0; i < count; i += 8)
    put8AcCodes(acTable, codeIndices + i, maskedAc + i, sizeSum + i, bitsBuffer);
}

template <int SimdBytes, typename CodeType, typename SimdType>
void checkCodes(const HuffmanEncoder::LookupTable& acTable, const int8_t* ac8bit, const uint8_t* codeSizes, const CodeType* codes, int runCount, SimdType indices, SimdType runZeroes)
{
#if 1 && defined(_DEBUG)
  alignas(SimdBytes) int8_t zeroes[SimdBytes], ind[SimdBytes];
  Platform::Cpu::SIMD<int8_t, SimdBytes>::store(ind, indices);
  Platform::Cpu::SIMD<int8_t, SimdBytes>::store(zeroes, runZeroes);
  for (int i = 0; i < runCount; i++)
  {
    AcCode acCode = getAcHuffmanCode(acTable, ac8bit[ind[i]], zeroes[i]);
    assert(acCode.size == codeSizes[i] && acCode.code == codes[i]);
  }
#else
  (void)acTable; (void)ac8bit; (void)codeSizes; (void)codes; (void)runCount; (void)indices; (void)runZeroes;
#endif
}

template <int SimdBytes, int w>
bool loadAcIndices(const int8_t* acIndices, typename Platform::Cpu::SIMD<int8_t, SimdBytes>::NativeType& pindices,
  typename Platform::Cpu::SIMD<int8_t, SimdBytes>::NativeType& runZeroes, int8_t* zeroes)
{
  typedef Platform::Cpu::SIMD<int8_t, SimdBytes> Simd;
  typedef typename Simd::Type SimdType;

  typename Simd::NativeType indices = Simd::load(acIndices + w * SimdBytes);
  runZeroes = SimdType{indices} - (w == 0 ? Simd::template shiftItemsLeft<1, -1>(indices) : Simd::template shiftItemsLeft<1>(indices, pindices)) - Simd::populate(1);
  pindices = indices;
  Simd::store(zeroes + w * SimdBytes, runZeroes);
  return (SimdType{runZeroes} < Simd::populate(16)).allTrue();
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
        putEndOfBlockCode(acTable, bitsBuffer);
        continue;
      }
      if (quality == Low && mask != 0xffffffffffffffffull)
      {
        bool haveTrailingZeroes = mask < (1ull << 62);
#if 1
        alignas(simdBytes) int8_t acIndices[63 + runsLookupTable11Bit.DstBufferPadding];
        int runCount = runsLookupTable11Bit.getMaskAcIndices(mask, acIndices);

        for (int i = 0, prev = -1; i < runCount; i++) // 7/13/20/53 runs average for 75/90/95/100% quality respectively
        {
          int currRun = acIndices[i];
          int runLength = currRun - prev;
          prev = currRun;
#else
        for (int currRun = -1; mask;) // 7/13/20/53 runs average for 75/90/95/100% quality respectively
        {
          int runLength = Platform::Cpu::leastSignificantSetBit<uint64_t>(mask) + 1;
          mask >>= runLength;
          currRun += runLength;
#endif
          AcCode acCode = getAcHuffmanCode(acTable, ac8bit[currRun], (runLength - 1) & 0xf);
          for (int cntZero = runLength - 1; cntZero >= 16; cntZero -= 16)
            bitsBuffer.putBits(acTable.getCode(0xf0), acTable.getSize(0xf0));
          bitsBuffer.putBits(acCode.code, acCode.size);
        }
        if (haveTrailingZeroes)
          putEndOfBlockCode(acTable, bitsBuffer);
        continue;
      }

      if (mask < 0x100000000ull && SimdLength > 1)
      {
        typedef Platform::Cpu::SIMD<int8_t, simdBytes> Simd;
        typedef typename Simd::Type SimdType;
        alignas(simdBytes) int8_t acIndices[32 + runsLookupTable7Bit.DstBufferPadding] = {};
        alignas(simdBytes) uint8_t maskedAc[32], codeIndices[32];
        int runCount = runsLookupTable7Bit.getMaskAcIndices(mask, acIndices);

        alignas(simdBytes) int8_t zeroes[32];
        typename Simd::NativeType indices, runZeroes;

        bool noLongRuns = loadAcIndices<simdBytes, 0>(acIndices, indices, runZeroes, zeroes);
        lookupAcCodeIndices<simdBytes, 0, 31>(indices, ac8bit, runZeroes, codeIndices, maskedAc);
        if (simdBytes == 16 && runCount > 16)
        {
          noLongRuns = loadAcIndices<simdBytes, 1>(acIndices, indices, runZeroes, zeroes) && noLongRuns;
          lookupAcCodeIndices<simdBytes, 16, 31>(indices, ac8bit, runZeroes, codeIndices + 16, maskedAc + 16);
        }

        if (noLongRuns)
          putMaskedAcCodes(acTable, codeIndices, maskedAc, runCount, bitsBuffer);
        else
          putMaskedAcCodes(acTable, codeIndices, maskedAc, runCount, zeroes, bitsBuffer);

        putEndOfBlockCode(acTable, bitsBuffer);
        continue;
      }
      if (mask != 0xffffffffffffffffull && SimdLength > 1)
      {
        typedef Platform::Cpu::SIMD<int8_t, simdBytes> Simd;
        typedef typename Simd::Type SimdType;
        alignas(simdBytes) int8_t acIndices[64 + runsLookupTable11Bit.DstBufferPadding] = {};
        int runCount = runsLookupTable11Bit.getMaskAcIndices(mask, acIndices);

#if 0
        alignas(simdBytes) uint8_t codeIndices[64], maskedAc[64];
        alignas(simdBytes) int8_t zeroes[64];
        typename Simd::NativeType indices, runZeroes;

        bool noLongRuns = loadAcIndices<simdBytes, 0>(acIndices, indices, runZeroes, zeroes);
        lookupAcCodeIndices<simdBytes, 0, 63>(indices, ac8bit, runZeroes, codeIndices, maskedAc);
        if (simdBytes == 16)
        {
          noLongRuns = loadAcIndices<simdBytes, 1>(acIndices, indices, runZeroes, zeroes) && noLongRuns;
          lookupAcCodeIndices<simdBytes, 16, 63>(indices, ac8bit, runZeroes, codeIndices + 16, maskedAc + 16);
        }

        if (runCount > 32)
        {
          constexpr int w = 32 / simdBytes;
          noLongRuns = loadAcIndices<simdBytes, w>(acIndices, indices, runZeroes, zeroes) && noLongRuns;
          lookupAcCodeIndices<simdBytes, 32, 63>(indices, ac8bit, runZeroes, codeIndices + 32, maskedAc + 32);
          if (simdBytes == 16)
          {
            noLongRuns = loadAcIndices<simdBytes, w+1>(acIndices, indices, runZeroes, zeroes) && noLongRuns;
            lookupAcCodeIndices<simdBytes, 48, 63>(indices, ac8bit, runZeroes, codeIndices + 48, maskedAc + 48);
          }
        }

        if (noLongRuns)
          putMaskedAcCodes(acTable, codeIndices, maskedAc, runCount, bitsBuffer);
        else
          putMaskedAcCodes(acTable, codeIndices, maskedAc, runCount, zeroes, bitsBuffer);
#elif 1
        constexpr int simdWordCount = 64 / simdBytes;
        alignas(simdBytes) uint8_t codeIndices[64], maskedAc[64], codeSizeSum2[64], codeSizeSum8[64];
        alignas(simdBytes) int8_t zeroes[64];
        typename Simd::NativeType indices, runZeroes;

        bool noLongRuns = false;
        if (runCount <= 32)
        {
          noLongRuns = loadAcIndices<simdBytes, 0>(acIndices, indices, runZeroes, zeroes);
#if 1
          int codesPerWord = lookupAcHuffmanCodeSizes<simdBytes, 0, 63, true>(acTable, indices, runCount, ac8bit, runZeroes, codeIndices, maskedAc, codeSizeSum2, codeSizeSum8);
          if (simdBytes == 16 && runCount > 16)
          {
            noLongRuns = loadAcIndices<simdBytes, 1>(acIndices, indices, runZeroes, zeroes) && noLongRuns;
            int cpw = lookupAcHuffmanCodeSizes<simdBytes, 16, 63, true>(acTable, indices, runCount - 16, ac8bit, runZeroes, codeIndices + 16, maskedAc + 16, codeSizeSum2 + 16, codeSizeSum8 + 16);
            codesPerWord = std::min(codesPerWord, cpw);
          }

          if (noLongRuns)
          {
            if (codesPerWord == 8)
              putMaskedAcCodes<8>(acTable, runCount, codeIndices, maskedAc, codeSizeSum8, bitsBuffer);
            else if (codesPerWord == 4)
              putMaskedAcCodes<4>(acTable, runCount, codeIndices, maskedAc, codeSizeSum2, bitsBuffer);
            else
              putMaskedAcCodes<2>(acTable, runCount, codeIndices, maskedAc, codeSizeSum2, bitsBuffer);
          }
          else
            putMaskedAcCodes(acTable, codeIndices, maskedAc, runCount, zeroes, bitsBuffer);

          if (mask < (1ull << 62))
            putEndOfBlockCode(acTable, bitsBuffer);
          continue;
#else
          lookupAcCodeIndices<simdBytes, 0, 63>(indices, ac8bit, runZeroes, codeIndices, maskedAc);
          if (simdBytes == 16)
          {
            noLongRuns = loadAcIndices<simdBytes, 1>(acIndices, indices, runZeroes, zeroes) && noLongRuns;
            lookupAcCodeIndices<simdBytes, 16, 63>(indices, ac8bit, runZeroes, codeIndices + 16, maskedAc + 16);
          }
#endif
        }
        else
        {
          noLongRuns = loadAcIndices<simdBytes, 0>(acIndices, indices, runZeroes, zeroes);
          int codesPerWord = lookupAcHuffmanCodeSizes<simdBytes, 0, 63, false>(acTable, indices, 32, ac8bit, runZeroes, codeIndices, maskedAc, codeSizeSum2, codeSizeSum8);
          if (simdBytes == 16)
          {
            noLongRuns = loadAcIndices<simdBytes, 1>(acIndices, indices, runZeroes, zeroes) && noLongRuns;
            int cpw = lookupAcHuffmanCodeSizes<simdBytes, 16, 63, false>(acTable, indices, 32, ac8bit, runZeroes, codeIndices + 16, maskedAc + 16, codeSizeSum2 + 16, codeSizeSum8 + 16);
            codesPerWord = std::min(codesPerWord, cpw);
          }

          if (noLongRuns)
          {
            if (codesPerWord == 8)
              putMaskedAcCodes<8, 32>(acTable, codeIndices, maskedAc, codeSizeSum8, bitsBuffer);
            else if (codesPerWord == 4)
              putMaskedAcCodes<4, 32>(acTable, codeIndices, maskedAc, codeSizeSum2, bitsBuffer);
            else
              putMaskedAcCodes<2, 32>(acTable, codeIndices, maskedAc, codeSizeSum2, bitsBuffer);
          }
          else
            putMaskedAcCodes(acTable, codeIndices, maskedAc, 32, zeroes, bitsBuffer);

          runCount -= 32;

#if 1
          constexpr int w = simdWordCount / 2;
          noLongRuns = loadAcIndices<simdBytes, w>(acIndices, indices, runZeroes, zeroes - 32);
          codesPerWord = lookupAcHuffmanCodeSizes<simdBytes, 32, 63, true>(acTable, indices, runCount, ac8bit, runZeroes, codeIndices, maskedAc, codeSizeSum2, codeSizeSum8);
          if (simdBytes == 16)
          {
            noLongRuns = loadAcIndices<simdBytes, w + 1>(acIndices, indices, runZeroes, zeroes - 32) && noLongRuns;
            int cpw = lookupAcHuffmanCodeSizes<simdBytes, 48, 63, true>(acTable, indices, runCount - 16, ac8bit, runZeroes, codeIndices + 16, maskedAc + 16, codeSizeSum2 + 16, codeSizeSum8 + 16);
            codesPerWord = std::min(codesPerWord, cpw);
          }

          if (noLongRuns)
          {
            if (codesPerWord == 8)
              putMaskedAcCodes<8>(acTable, runCount, codeIndices, maskedAc, codeSizeSum8, bitsBuffer);
            else if (codesPerWord == 4)
              putMaskedAcCodes<4>(acTable, runCount, codeIndices, maskedAc, codeSizeSum2, bitsBuffer);
            else
              putMaskedAcCodes<2>(acTable, runCount, codeIndices, maskedAc, codeSizeSum2, bitsBuffer);
          }
          else
            putMaskedAcCodes(acTable, codeIndices, maskedAc, runCount, zeroes, bitsBuffer);

          if (mask < (1ull << 62))
            putEndOfBlockCode(acTable, bitsBuffer);
          continue;
#else
          constexpr int w = simdWordCount / 2;
          noLongRuns = loadAcIndices<simdBytes, w>(acIndices, indices, runZeroes, zeroes - 32);
          lookupAcCodeIndices<simdBytes, 32, 63>(indices, ac8bit, runZeroes, codeIndices, maskedAc);
          if (simdBytes == 16)
          {
            noLongRuns = loadAcIndices<simdBytes, w + 1>(acIndices, indices, runZeroes, zeroes - 32) && noLongRuns;
            lookupAcCodeIndices<simdBytes, 48, 63>(indices, ac8bit, runZeroes, codeIndices + 16, maskedAc + 16);
          }
#endif
        }

        if (noLongRuns)
          putMaskedAcCodes(acTable, codeIndices, maskedAc, runCount, bitsBuffer);
        else
          putMaskedAcCodes(acTable, codeIndices, maskedAc, runCount, zeroes, bitsBuffer);
#else
        alignas(simdBytes) uint8_t codeSizes[simdBytes];
        alignas(simdBytes) uint32_t codes[simdBytes];

        SimdType unit = Simd::populate(1), trh = Simd::populate(16);
        SimdType indices = Simd::load(acIndices);
        SimdType runZeroes = indices - Simd::template shiftItemsLeft<1, -1>(indices) - unit;

        int codesPerWord = lookupAcHuffmanCodes<simdBytes, 0, 63>(acTable, indices, ac8bit, runZeroes, codeSizes, codes);
        checkCodes<simdBytes>(acTable, ac8bit, codeSizes, codes, std::min(runCount, simdBytes), indices, runZeroes);

        if (1 && runCount > 32 && (runZeroes < trh).allTrue())
        {
          if (codesPerWord == 8)
            put32AcCode<8>(codes, codeSizes, bitsBuffer);
          else if (codesPerWord == 4)
            put32AcCode<4>(codes, codeSizes, bitsBuffer);
          else
            put32AcCode<2>(codes, codeSizes, bitsBuffer);
        }
        else
          putAcCodes<simdBytes>(acTable, codes, codeSizes, std::min(runCount, simdBytes), runZeroes, bitsBuffer, (runZeroes < trh).allTrue());

        if (simdBytes < 32 && runCount > simdBytes)
        {
          SimdType prevIndices = indices;
          indices = Simd::load(acIndices + simdBytes);
          runZeroes = indices - Simd::shiftItemsLeft<1>(indices, prevIndices) - unit;

          lookupAcHuffmanCodes<simdBytes, simdBytes, 63>(acTable, indices, ac8bit, runZeroes, codeSizes + simdBytes, codes + simdBytes);
          checkCodes<simdBytes>(acTable, ac8bit, codeSizes + simdBytes, codes + simdBytes, std::min(runCount - simdBytes, simdBytes), indices, runZeroes);
          putAcCodes<simdBytes>(acTable, codes + simdBytes, codeSizes + simdBytes, std::min(runCount - simdBytes, simdBytes), runZeroes, bitsBuffer, (runZeroes < trh).allTrue());
        }
        if (runCount > 32)
        {
          SimdType prevIndices = indices;
          indices = Simd::load(acIndices + 32);
          runZeroes = indices - Simd::shiftItemsLeft<1>(indices, prevIndices) - unit;

          lookupAcHuffmanCodes<simdBytes, 32, 63>(acTable, indices, ac8bit, runZeroes, codeSizes + 32, codes + 32);
          checkCodes<simdBytes>(acTable, ac8bit, codeSizes + 32, codes + 32, std::min(runCount - 32, simdBytes), indices, runZeroes);
          putAcCodes<simdBytes>(acTable, codes + 32, codeSizes + 32, std::min(runCount - 32, simdBytes), runZeroes, bitsBuffer, (runZeroes < trh).allTrue());
        }
        if (simdBytes < 32 && runCount > 32 + simdBytes)
        {
          SimdType prevIndices = indices;
          indices = Simd::load(acIndices + 32 + simdBytes);
          runZeroes = indices - Simd::shiftItemsLeft<1>(indices, prevIndices) - unit;

          lookupAcHuffmanCodes<simdBytes, 32 + simdBytes, 63>(acTable, indices, ac8bit, runZeroes, codeSizes + 32 + simdBytes, codes + 32 + simdBytes);
          checkCodes<simdBytes>(acTable, ac8bit, codeSizes + 32 + simdBytes, codes + 32 + simdBytes, std::min(runCount - 32 - simdBytes, simdBytes), indices, runZeroes);
          putAcCodes<simdBytes>(acTable, codes + 32 + simdBytes, codeSizes + 32 + simdBytes, std::min(runCount - 32 - simdBytes, simdBytes), runZeroes, bitsBuffer, (runZeroes < trh).allTrue());
        }
#endif

        if (mask < (1ull << 62))
          putEndOfBlockCode(acTable, bitsBuffer);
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
        putEndOfBlockCode(acTable, bitsBuffer);
    }
  }

  return bitsBuffer.flush();
}

}
