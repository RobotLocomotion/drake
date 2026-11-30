#include "drake/systems/sensors/lcm_image_array_to_images.h"

#include <cstdint>
#include <cstring>
#include <fstream>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <fmt/format.h>
#include <gtest/gtest.h>
#include <zlib.h>

#include "drake/common/find_resource.h"
#include "drake/lcmt_image_array.hpp"
#include "drake/systems/sensors/image.h"

namespace drake {
namespace systems {
namespace sensors {
namespace {

void LoadImageData(const std::string& filename, lcmt_image* image) {
  std::ifstream is(filename, std::ios::binary);
  EXPECT_TRUE(is.good());

  image->data.clear();
  while (true) {
    uint8_t c = is.get();
    if (is.eof()) {
      break;
    }
    image->data.push_back(c);
  }

  EXPECT_TRUE(is.eof());
  EXPECT_FALSE(is.bad());
  image->size = image->data.size();
}

void DecodeImageArray(LcmImageArrayToImages* dut,
                      const lcmt_image_array& lcm_images,
                      ImageRgba8U* color_image, ImageDepth32F* depth_image,
                      ImageLabel16I* label_image) {
  std::unique_ptr<Context<double>> context = dut->CreateDefaultContext();
  dut->image_array_t_input_port().FixValue(context.get(), lcm_images);

  *color_image = dut->color_image_output_port().Eval<ImageRgba8U>(*context);
  *depth_image = dut->depth_image_output_port().Eval<ImageDepth32F>(*context);
  *label_image = dut->label_image_output_port().Eval<ImageLabel16I>(*context);
}

GTEST_TEST(LcmImageArrayToImagesTest, EmptyArrayTest) {
  lcmt_image_array lcm_images{};

  // Populate our expected images with some width/height and expect they're
  // cleared.
  ImageRgba8U color_image(32, 32);
  ImageDepth32F depth_image(32, 32);
  ImageLabel16I label_image(32, 32);
  LcmImageArrayToImages dut;

  DecodeImageArray(&dut, lcm_images, &color_image, &depth_image, &label_image);
  EXPECT_EQ(color_image.size(), 0);
  EXPECT_EQ(depth_image.size(), 0);
  EXPECT_EQ(label_image.size(), 0);
}

GTEST_TEST(LcmImageArrayToImagesTest, JpegTest) {
  // Start with an empty color image and expect that it will be populated.
  ImageRgba8U color_image;

  // Start with populated depth and label images, expect they will be cleared.
  ImageDepth32F depth_image(32, 32);
  ImageLabel16I label_image(32, 32);

  lcmt_image jpeg_image{};
  jpeg_image.width = 32;
  jpeg_image.height = 32;
  jpeg_image.row_stride = jpeg_image.width * 3;
  jpeg_image.bigendian = 0;
  jpeg_image.pixel_format = lcmt_image::PIXEL_FORMAT_RGB;
  jpeg_image.channel_type = lcmt_image::CHANNEL_TYPE_UINT8;
  jpeg_image.compression_method = lcmt_image::COMPRESSION_METHOD_JPEG;
  LoadImageData(FindResourceOrThrow("drake/systems/sensors/test/jpeg_test.jpg"),
                &jpeg_image);

  lcmt_image_array lcm_images{};
  lcm_images.num_images = 1;
  lcm_images.images.push_back(jpeg_image);

  LcmImageArrayToImages dut;
  DecodeImageArray(&dut, lcm_images, &color_image, &depth_image, &label_image);
  EXPECT_EQ(color_image.size(), 32 * 32 * 4);
  EXPECT_EQ(depth_image.size(), 0);
  EXPECT_EQ(label_image.size(), 0);
}

GTEST_TEST(LcmImageArrayToImagesTest, PngTest) {
  lcmt_image png_image{};
  png_image.width = 32;
  png_image.height = 32;
  png_image.row_stride = png_image.width * 3;
  png_image.bigendian = 0;
  png_image.pixel_format = lcmt_image::PIXEL_FORMAT_RGB;
  png_image.channel_type = lcmt_image::CHANNEL_TYPE_UINT8;
  png_image.compression_method = lcmt_image::COMPRESSION_METHOD_PNG;
  LoadImageData(
      FindResourceOrThrow("drake/systems/sensors/test/png_color_test.png"),
      &png_image);

  lcmt_image_array lcm_images{};
  lcm_images.num_images = 1;
  lcm_images.images.push_back(png_image);

  png_image.row_stride = png_image.width * 2;
  png_image.pixel_format = lcmt_image::PIXEL_FORMAT_DEPTH;
  png_image.channel_type = lcmt_image::CHANNEL_TYPE_UINT16;
  LoadImageData(
      FindResourceOrThrow("drake/systems/sensors/test/png_gray16_test.png"),
      &png_image);

  ++lcm_images.num_images;
  lcm_images.images.push_back(png_image);

  png_image.pixel_format = lcmt_image::PIXEL_FORMAT_LABEL;
  png_image.channel_type = lcmt_image::CHANNEL_TYPE_INT16;

  ++lcm_images.num_images;
  lcm_images.images.push_back(png_image);

  LcmImageArrayToImages dut;
  ImageRgba8U color_image;
  ImageDepth32F depth_image;
  ImageLabel16I label_image;

  DecodeImageArray(&dut, lcm_images, &color_image, &depth_image, &label_image);
  EXPECT_EQ(color_image.size(), 32 * 32 * 4);
  EXPECT_EQ(depth_image.size(), 32 * 32);
  EXPECT_EQ(label_image.size(), 32 * 32);
}

// Returns a 2x2 lcm image with the given format, holding the given values
// (in the machine's byte order) in `data`.
template <typename T>
lcmt_image MakeImage(int8_t pixel_format, int8_t channel_type,
                     const std::vector<T>& values) {
  lcmt_image image{};
  image.width = 2;
  image.height = 2;
  image.row_stride = 2 * values.size() / 4 * sizeof(T);
  image.data.resize(values.size() * sizeof(T));
  std::memcpy(image.data.data(), values.data(), image.data.size());
  image.size = image.data.size();
  image.pixel_format = pixel_format;
  image.channel_type = channel_type;
  image.compression_method = lcmt_image::COMPRESSION_METHOD_NOT_COMPRESSED;
  return image;
}

void DecodeImage(const lcmt_image& image, ImageRgba8U* color_image,
                 ImageDepth32F* depth_image, ImageLabel16I* label_image) {
  lcmt_image_array lcm_images{};
  lcm_images.num_images = 1;
  lcm_images.images.push_back(image);
  LcmImageArrayToImages dut;
  DecodeImageArray(&dut, lcm_images, color_image, depth_image, label_image);
}

// Uncompressed images keep every byte of their data, whatever the size of a
// channel.
GTEST_TEST(LcmImageArrayToImagesTest, UncompressedTest) {
  ImageRgba8U color_image;
  ImageDepth32F depth_image;
  ImageLabel16I label_image;

  std::vector<uint8_t> rgba;
  for (int i = 0; i < 16; ++i) rgba.push_back(10 + i);
  DecodeImage(MakeImage(lcmt_image::PIXEL_FORMAT_RGBA,
                        lcmt_image::CHANNEL_TYPE_UINT8, rgba),
              &color_image, &depth_image, &label_image);
  ASSERT_EQ(color_image.size(), 16);
  EXPECT_EQ(color_image.at(1, 1)[3], 25);

  DecodeImage(MakeImage(lcmt_image::PIXEL_FORMAT_DEPTH,
                        lcmt_image::CHANNEL_TYPE_FLOAT32,
                        std::vector<float>{1, 2, 3, 4}),
              &color_image, &depth_image, &label_image);
  ASSERT_EQ(depth_image.size(), 4);
  EXPECT_EQ(depth_image.at(0, 0)[0], 1);
  EXPECT_EQ(depth_image.at(1, 0)[0], 2);
  EXPECT_EQ(depth_image.at(0, 1)[0], 3);
  EXPECT_EQ(depth_image.at(1, 1)[0], 4);

  // Uint16 depths are in millimeters.
  DecodeImage(
      MakeImage(lcmt_image::PIXEL_FORMAT_DEPTH, lcmt_image::CHANNEL_TYPE_UINT16,
                std::vector<uint16_t>{1000, 2000, 3000, 4000}),
      &color_image, &depth_image, &label_image);
  ASSERT_EQ(depth_image.size(), 4);
  EXPECT_EQ(depth_image.at(1, 1)[0], 4);

  DecodeImage(
      MakeImage(lcmt_image::PIXEL_FORMAT_LABEL, lcmt_image::CHANNEL_TYPE_INT16,
                std::vector<int16_t>{1, 2, 3, 4}),
      &color_image, &depth_image, &label_image);
  ASSERT_EQ(label_image.size(), 4);
  EXPECT_EQ(label_image.at(0, 0)[0], 1);
  EXPECT_EQ(label_image.at(1, 1)[0], 4);
}

// An uncompressed image whose data is too short is rejected, not read past.
GTEST_TEST(LcmImageArrayToImagesTest, UncompressedShortDataTest) {
  // Start with nonempty images, so we can see them cleared.
  ImageRgba8U color_image(2, 2);
  ImageDepth32F depth_image(2, 2);
  ImageLabel16I label_image(2, 2);

  lcmt_image image =
      MakeImage(lcmt_image::PIXEL_FORMAT_RGBA, lcmt_image::CHANNEL_TYPE_UINT8,
                std::vector<uint8_t>(15, 7));
  // Even if the message claims more data than it has.
  image.size = 16;
  image.row_stride = 8;
  DecodeImage(image, &color_image, &depth_image, &label_image);
  EXPECT_EQ(color_image.size(), 0);

  image =
      MakeImage(lcmt_image::PIXEL_FORMAT_DEPTH,
                lcmt_image::CHANNEL_TYPE_FLOAT32, std::vector<float>{1, 2, 3});
  image.row_stride = 8;
  DecodeImage(image, &color_image, &depth_image, &label_image);
  EXPECT_EQ(depth_image.size(), 0);
}

// Uncompressed rows must be tightly packed.
GTEST_TEST(LcmImageArrayToImagesTest, UncompressedRowStrideTest) {
  ImageRgba8U color_image(2, 2);
  ImageDepth32F depth_image;
  ImageLabel16I label_image;

  lcmt_image image =
      MakeImage(lcmt_image::PIXEL_FORMAT_RGBA, lcmt_image::CHANNEL_TYPE_UINT8,
                std::vector<uint8_t>(16, 7));
  ASSERT_EQ(image.row_stride, 8);
  image.row_stride = 12;
  DecodeImage(image, &color_image, &depth_image, &label_image);
  EXPECT_EQ(color_image.size(), 0);
}

// Header dimensions that can't describe an image are rejected, for every
// compression method, before anything is sized from them.
GTEST_TEST(LcmImageArrayToImagesTest, BadDimensionsTest) {
  const std::vector<std::pair<int, int>> bad_sizes{
      {-2, 2},
      {2, -2},
      {0, 0},
      {0, 2},
      {2, 0},
      // Too big to hold in an Image, or to allocate from a tiny message.
      {30000, 30000},
      {65536, 65536},
      {std::numeric_limits<int>::max(), 2},
      {std::numeric_limits<int>::max(), std::numeric_limits<int>::max()}};
  const std::vector<int8_t> methods{
      lcmt_image::COMPRESSION_METHOD_NOT_COMPRESSED,
      lcmt_image::COMPRESSION_METHOD_ZLIB, lcmt_image::COMPRESSION_METHOD_JPEG,
      lcmt_image::COMPRESSION_METHOD_PNG};
  for (const auto& [width, height] : bad_sizes) {
    for (const int8_t method : methods) {
      SCOPED_TRACE(fmt::format("{}x{} method {}", width, height, method));
      // Start with nonempty images, so we can see them cleared.
      ImageRgba8U color_image(2, 2);
      ImageDepth32F depth_image(2, 2);
      ImageLabel16I label_image(2, 2);
      lcmt_image image = MakeImage(lcmt_image::PIXEL_FORMAT_RGBA,
                                   lcmt_image::CHANNEL_TYPE_UINT8,
                                   std::vector<uint8_t>(16, 7));
      image.width = width;
      image.height = height;
      image.row_stride = 4 * width;
      image.compression_method = method;
      DecodeImage(image, &color_image, &depth_image, &label_image);
      EXPECT_EQ(color_image.size(), 0);
    }
  }
}

// The length of zlib data is taken from the data itself, not from the `size`
// field of the message.
GTEST_TEST(LcmImageArrayToImagesTest, ZlibTest) {
  ImageRgba8U color_image;
  ImageDepth32F depth_image;
  ImageLabel16I label_image;

  std::vector<uint8_t> rgba;
  for (int i = 0; i < 16; ++i) rgba.push_back(10 + i);
  lcmt_image image = MakeImage(lcmt_image::PIXEL_FORMAT_RGBA,
                               lcmt_image::CHANNEL_TYPE_UINT8, rgba);
  uLongf compressed_size = compressBound(rgba.size());
  std::vector<uint8_t> compressed(compressed_size);
  ASSERT_EQ(
      compress(compressed.data(), &compressed_size, rgba.data(), rgba.size()),
      Z_OK);
  compressed.resize(compressed_size);
  image.data = compressed;
  image.size = compressed.size();
  image.compression_method = lcmt_image::COMPRESSION_METHOD_ZLIB;

  DecodeImage(image, &color_image, &depth_image, &label_image);
  ASSERT_EQ(color_image.size(), 16);
  EXPECT_EQ(color_image.at(1, 1)[3], 25);

  // A message that claims more data than it has does not make us read past it.
  image.data.resize(image.data.size() / 2);
  image.size = compressed.size();
  DecodeImage(image, &color_image, &depth_image, &label_image);
  EXPECT_EQ(color_image.size(), 0);
}

// Data that decompresses to fewer bytes than the header implies is rejected.
GTEST_TEST(LcmImageArrayToImagesTest, ZlibShortOutputTest) {
  ImageRgba8U color_image(2, 2);
  ImageDepth32F depth_image(2, 2);
  ImageLabel16I label_image(2, 2);

  // A 2x2 RGBA header needs 16 bytes, but we compress only 15.
  const std::vector<uint8_t> rgba(15, 7);
  lcmt_image image =
      MakeImage(lcmt_image::PIXEL_FORMAT_RGBA, lcmt_image::CHANNEL_TYPE_UINT8,
                std::vector<uint8_t>(16, 7));
  uLongf compressed_size = compressBound(rgba.size());
  std::vector<uint8_t> compressed(compressed_size);
  ASSERT_EQ(
      compress(compressed.data(), &compressed_size, rgba.data(), rgba.size()),
      Z_OK);
  compressed.resize(compressed_size);
  image.data = compressed;
  image.size = compressed.size();
  image.compression_method = lcmt_image::COMPRESSION_METHOD_ZLIB;
  DecodeImage(image, &color_image, &depth_image, &label_image);
  EXPECT_EQ(color_image.size(), 0);

  // The 2x2 FLOAT32 depth header (16 bytes) with 2x2 uint16 data (8 bytes).
  image = MakeImage(lcmt_image::PIXEL_FORMAT_DEPTH,
                    lcmt_image::CHANNEL_TYPE_FLOAT32,
                    std::vector<float>{1, 2, 3, 4});
  const std::vector<uint16_t> shorts{1, 2, 3, 4};
  compressed_size = compressBound(sizeof(uint16_t) * shorts.size());
  compressed.resize(compressed_size);
  ASSERT_EQ(compress(compressed.data(), &compressed_size,
                     reinterpret_cast<const uint8_t*>(shorts.data()),
                     sizeof(uint16_t) * shorts.size()),
            Z_OK);
  compressed.resize(compressed_size);
  image.data = compressed;
  image.size = compressed.size();
  image.compression_method = lcmt_image::COMPRESSION_METHOD_ZLIB;
  DecodeImage(image, &color_image, &depth_image, &label_image);
  EXPECT_EQ(depth_image.size(), 0);
}

}  // namespace
}  // namespace sensors
}  // namespace systems
}  // namespace drake
