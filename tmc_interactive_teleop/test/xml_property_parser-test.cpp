/*
Copyright (c) 2026 TOYOTA MOTOR CORPORATION
All rights reserved.
Redistribution and use in source and binary forms, with or without
modification, are permitted (subject to the limitations in the disclaimer
below) provided that the following conditions are met:
* Redistributions of source code must retain the above copyright notice, this
  list of conditions and the following disclaimer.
* Redistributions in binary form must reproduce the above copyright notice,
  this list of conditions and the following disclaimer in the documentation
  and/or other materials provided with the distribution.
* Neither the name of the copyright holder nor the names of its contributors may be used
  to endorse or promote products derived from this software without specific
  prior written permission.
NO EXPRESS OR IMPLIED LICENSES TO ANY PARTY'S PATENT RIGHTS ARE GRANTED BY THIS
LICENSE. THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
"AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE
GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT
OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH
DAMAGE.
*/

#include "../src/xml_property_parser.hpp"
#include <string>
#include <vector>
#include <gtest/gtest.h>

namespace tmc_interactive_teleop {

TEST(XmlPropertyParserTest, ConstructFail) { EXPECT_ANY_THROW(XmlPropertyParser parser("./non_exist.xml")); }

// Normal case for reading element value
TEST(XmlPropertyParserTest, ParseElementNormalCase) {
  XmlPropertyParser parser("./config/xml_property_parser_normal.xml");

  std::string value_string;
  EXPECT_TRUE(parser.ParseElement("root.string", value_string));
  EXPECT_EQ("Hoge", value_string);

  EXPECT_TRUE(parser.ParseElement("root.parent.child.child2.string", value_string));
  EXPECT_EQ("HogeHoge", value_string);

  double value_double = 0.0;
  EXPECT_TRUE(parser.ParseElement("root.double", value_double));
  EXPECT_FLOAT_EQ(2.0, value_double);

  EXPECT_TRUE(parser.ParseElement("root.parent.child.child2.double", value_double));
  EXPECT_FLOAT_EQ(4.0, value_double);

  int32_t value_int = 0;
  EXPECT_TRUE(parser.ParseElement("root.int", value_int));
  EXPECT_EQ(3, value_int);

  EXPECT_TRUE(parser.ParseElement("root.parent.child.child2.int", value_int));
  EXPECT_EQ(5, value_int);
}

// Abnormal case for reading element value
TEST(XmlPropertyParserTest, ParseElementFailCase) {
  XmlPropertyParser parser("./config/xml_property_parser_fail.xml");

  std::string value_string;
  EXPECT_FALSE(parser.ParseElement("root.non_exist_element", value_string));

  double value_double = 0.0;
  EXPECT_FALSE(parser.ParseElement("root.non_exist_element", value_double));
  EXPECT_FALSE(parser.ParseElement("root.fail_element_double", value_double));
  EXPECT_FALSE(parser.ParseElement("root.child.child2.fail_element_double", value_double));

  int32_t value_int = 0;
  EXPECT_FALSE(parser.ParseElement("root.non_exist_element", value_int));
  EXPECT_FALSE(parser.ParseElement("root.fail_element_int", value_int));
  EXPECT_FALSE(parser.ParseElement("root.fail_element_int2", value_int));
  EXPECT_FALSE(parser.ParseElement("root.child.child2.fail_element_int", value_int));
}

// Normal case for reading attribute value
TEST(XmlPropertyParserTest, ParseAttributeNormalCase) {
  XmlPropertyParser parser("./config/xml_property_parser_normal.xml");

  std::string value_string;
  EXPECT_TRUE(parser.ParseAttribute("root.string", "value", value_string));
  EXPECT_EQ("attr_hoge", value_string);

  EXPECT_TRUE(parser.ParseAttribute("root.parent.child.child2.string", "value2", value_string));
  EXPECT_EQ("attr_hoge2", value_string);

  double value_double = 0.0;
  EXPECT_TRUE(parser.ParseAttribute("root.double", "value", value_double));
  EXPECT_FLOAT_EQ(1.0, value_double);

  EXPECT_TRUE(parser.ParseAttribute("root.parent.child.child2.double", "value2", value_double));
  EXPECT_FLOAT_EQ(3.0, value_double);

  int32_t value_int = 0;
  EXPECT_TRUE(parser.ParseAttribute("root.int", "value", value_int));
  EXPECT_EQ(4, value_int);

  EXPECT_TRUE(parser.ParseAttribute("root.parent.child.child2.int", "value2", value_int));
  EXPECT_EQ(6, value_int);
}

// Abnormal case for reading attribute value
TEST(XmlPropertyParserTest, ParseAttributeFailCase) {
  XmlPropertyParser parser("./config/xml_property_parser_fail.xml");

  std::string value_string;
  EXPECT_FALSE(parser.ParseAttribute("root.string", "non_exist_attribute", value_string));

  double value_double = 0.0;
  EXPECT_FALSE(parser.ParseAttribute("root.double", "non_exist_attribute", value_double));

  EXPECT_FALSE(parser.ParseAttribute("root.double2", "fail_attribute_double", value_double));

  EXPECT_FALSE(parser.ParseAttribute("root.parent2.child.child2.double", "fail_attribute_double", value_double));

  int32_t value_int = 0;
  EXPECT_FALSE(parser.ParseAttribute("root.int", "non_exist_attribute", value_int));

  EXPECT_FALSE(parser.ParseAttribute("root.int2", "fail_attribute_int", value_int));

  EXPECT_FALSE(parser.ParseAttribute("root.int3", "fail_attribute_int", value_int));

  EXPECT_FALSE(parser.ParseAttribute("root.parent2.child.child2.int", "fail_attribute_int", value_int));

  EXPECT_FALSE(parser.ParseAttribute("root.parent2.child.child2.int2", "fail_attribute_int", value_int));
}

// Normal case for reading child element value
TEST(XmlPropertyParserTest, ParseChildElementsNormalCase) {
  XmlPropertyParser parser("./config/xml_property_parser_normal.xml");

  std::vector<std::string> value_string;
  EXPECT_TRUE(parser.ParseChildElements("root.values", "string_array", value_string));
  ASSERT_EQ(3U, value_string.size());
  EXPECT_EQ("one", value_string.at(0));
  EXPECT_EQ("two", value_string.at(1));
  EXPECT_EQ("three", value_string.at(2));

  EXPECT_TRUE(parser.ParseChildElements("root.values4", "string_array", value_string));
  ASSERT_EQ(3U, value_string.size());
  EXPECT_EQ("four", value_string.at(0));
  EXPECT_EQ("five", value_string.at(1));
  EXPECT_EQ("six", value_string.at(2));

  std::vector<double> value_double;
  EXPECT_TRUE(parser.ParseChildElements("root.values2", "double_array", value_double));
  ASSERT_EQ(3U, value_double.size());
  EXPECT_FLOAT_EQ(6.0, value_double.at(0));
  EXPECT_FLOAT_EQ(7.0, value_double.at(1));
  EXPECT_FLOAT_EQ(8.0, value_double.at(2));

  EXPECT_TRUE(parser.ParseChildElements("root.values4", "double_array", value_double));
  ASSERT_EQ(3U, value_double.size());
  EXPECT_FLOAT_EQ(9.0, value_double.at(0));
  EXPECT_FLOAT_EQ(10.0, value_double.at(1));
  EXPECT_FLOAT_EQ(11.0, value_double.at(2));

  std::vector<int32_t> value_int;
  EXPECT_TRUE(parser.ParseChildElements("root.values3", "int_array", value_int));
  ASSERT_EQ(3U, value_int.size());
  EXPECT_EQ(9, value_int.at(0));
  EXPECT_EQ(10, value_int.at(1));
  EXPECT_EQ(11, value_int.at(2));

  EXPECT_TRUE(parser.ParseChildElements("root.values4", "int_array", value_int));
  ASSERT_EQ(3U, value_int.size());
  EXPECT_EQ(12, value_int.at(0));
  EXPECT_EQ(13, value_int.at(1));
  EXPECT_EQ(14, value_int.at(2));
}

// Abnormal case for reading child element value
TEST(XmlPropertyParserTest, ParseChildElementsFailCase) {
  XmlPropertyParser parser("./config/xml_property_parser_fail.xml");

  std::vector<std::string> value_string;
  EXPECT_FALSE(parser.ParseChildElements("root.elements_string", "non_exist_child", value_string));

  EXPECT_FALSE(parser.ParseChildElements("root.non_exist_parent", "string_array", value_string));

  std::vector<double> value_double;
  EXPECT_FALSE(parser.ParseChildElements("root.elements_double", "non_exist_child", value_double));

  EXPECT_FALSE(parser.ParseChildElements("root.non_exist_parent", "double_array", value_double));

  EXPECT_FALSE(parser.ParseChildElements("root.elements_double2", "fail_double_array", value_double));

  EXPECT_FALSE(parser.ParseChildElements("root.elements_mix", "fail_double_array", value_double));

  std::vector<int32_t> value_int;
  EXPECT_FALSE(parser.ParseChildElements("root.elements_int", "non_exist_child", value_int));

  EXPECT_FALSE(parser.ParseChildElements("root.non_exist_parent", "int_array", value_int));

  EXPECT_FALSE(parser.ParseChildElements("root.elements_int2", "fail_int_array", value_int));

  EXPECT_FALSE(parser.ParseChildElements("root.elements_mix", "fail_int_array", value_int));
}

// Normal case for reading child attribute value
TEST(XmlPropertyParserTest, ParseChildAttributesNormalCase) {
  XmlPropertyParser parser("./config/xml_property_parser_normal.xml");

  std::vector<std::string> value_string;
  EXPECT_TRUE(parser.ParseChildAttributes("root.values2", "double_array", "value", value_string));
  ASSERT_EQ(3U, value_string.size());
  EXPECT_EQ("hoge1", value_string.at(0));
  EXPECT_EQ("hoge2", value_string.at(1));
  EXPECT_EQ("hoge3", value_string.at(2));

  EXPECT_TRUE(parser.ParseChildAttributes("root.values2", "double_array", "value2", value_string));
  ASSERT_EQ(3U, value_string.size());
  EXPECT_EQ("hoge12", value_string.at(0));
  EXPECT_EQ("hoge22", value_string.at(1));
  EXPECT_EQ("hoge32", value_string.at(2));

  EXPECT_TRUE(parser.ParseChildAttributes("root.values4", "int_array", "value", value_string));
  ASSERT_EQ(3U, value_string.size());
  EXPECT_EQ("hoge4", value_string.at(0));
  EXPECT_EQ("hoge5", value_string.at(1));
  EXPECT_EQ("hoge6", value_string.at(2));

  std::vector<double> value_double;
  EXPECT_TRUE(parser.ParseChildAttributes("root.values", "string_array", "value", value_double));
  ASSERT_EQ(3U, value_double.size());
  EXPECT_FLOAT_EQ(1.0, value_double.at(0));
  EXPECT_FLOAT_EQ(2.0, value_double.at(1));
  EXPECT_FLOAT_EQ(3.0, value_double.at(2));

  EXPECT_TRUE(parser.ParseChildAttributes("root.values3", "int_array", "value2", value_double));
  ASSERT_EQ(3U, value_double.size());
  EXPECT_FLOAT_EQ(9.0, value_double.at(0));
  EXPECT_FLOAT_EQ(10.0, value_double.at(1));
  EXPECT_FLOAT_EQ(11.0, value_double.at(2));

  EXPECT_TRUE(parser.ParseChildAttributes("root.values4", "string_array", "value", value_double));
  ASSERT_EQ(3U, value_double.size());
  EXPECT_FLOAT_EQ(12.0, value_double.at(0));
  EXPECT_FLOAT_EQ(13.0, value_double.at(1));
  EXPECT_FLOAT_EQ(14.0, value_double.at(2));

  std::vector<int32_t> value_int;
  EXPECT_TRUE(parser.ParseChildAttributes("root.values", "string_array", "value2", value_int));
  ASSERT_EQ(3U, value_int.size());
  EXPECT_EQ(1, value_int.at(0));
  EXPECT_EQ(2, value_int.at(1));
  EXPECT_EQ(3, value_int.at(2));

  EXPECT_TRUE(parser.ParseChildAttributes("root.values3", "int_array", "value", value_int));
  ASSERT_EQ(3U, value_int.size());
  EXPECT_EQ(9, value_int.at(0));
  EXPECT_EQ(10, value_int.at(1));
  EXPECT_EQ(11, value_int.at(2));

  EXPECT_TRUE(parser.ParseChildAttributes("root.values4", "double_array", "value", value_int));
  ASSERT_EQ(3U, value_int.size());
  EXPECT_EQ(15, value_int.at(0));
  EXPECT_EQ(16, value_int.at(1));
  EXPECT_EQ(17, value_int.at(2));
}

// Abnormal case for reading child attribute value
TEST(XmlPropertyParserTest, ParseChildAttributesFailCase) {
  XmlPropertyParser parser("./config/xml_property_parser_fail.xml");

  std::vector<std::string> value_string;
  EXPECT_FALSE(parser.ParseChildAttributes("root.non_exist_parent", "string_array", "value", value_string));

  EXPECT_FALSE(parser.ParseChildAttributes("root.attributes_string", "non_exist_child", "value", value_string));

  EXPECT_FALSE(parser.ParseChildAttributes("root.attributes_string", "string_array", "non_exist_value", value_string));

  // Mixed children without "value" attribute
  EXPECT_FALSE(parser.ParseChildAttributes("root.attributes_string2", "string_array", "value", value_string));

  std::vector<double> value_double;
  EXPECT_FALSE(parser.ParseChildAttributes("root.non_exist_parent", "double_array", "value", value_double));

  EXPECT_FALSE(parser.ParseChildAttributes("root.attributes_double", "non_exist_child", "value", value_double));

  EXPECT_FALSE(parser.ParseChildAttributes("root.attributes_double", "double_array", "non_exist_value", value_double));

  // Mixed children without "value" attribute
  EXPECT_FALSE(parser.ParseChildAttributes("root.attributes_double2", "double_array", "value", value_double));

  // Mixed children where "value" attribute is not of type double
  EXPECT_FALSE(parser.ParseChildAttributes("root.attributes_double3", "double_array", "value", value_double));

  EXPECT_FALSE(parser.ParseChildAttributes("root.attributes_mix", "double_array", "value", value_double));

  std::vector<int32_t> value_int;
  EXPECT_FALSE(parser.ParseChildAttributes("root.non_exist_parent", "int_array", "value", value_int));

  EXPECT_FALSE(parser.ParseChildAttributes("root.attributes_int", "non_exist_child", "value", value_int));

  EXPECT_FALSE(parser.ParseChildAttributes("root.attributes_int", "int_array", "non_exist_value", value_int));

  // Mixed children without "value" attribute
  EXPECT_FALSE(parser.ParseChildAttributes("root.attributes_int2", "int_array", "value", value_int));

  // Mixed children where "value" attribute is not of type int
  EXPECT_FALSE(parser.ParseChildAttributes("root.attributes_int3", "int_array", "value", value_int));

  EXPECT_FALSE(parser.ParseChildAttributes("root.attributes_int4", "int_array", "value", value_int));

  EXPECT_FALSE(parser.ParseChildAttributes("root.attributes_mix", "int_array", "value", value_int));
}

// Normal case for identifying element
TEST(XmlPropertyParserTest, GetElementByAttributeNormalCase) {
  XmlPropertyParser parser("./config/xml_property_parser_normal.xml");

  std::string value_string;
  EXPECT_TRUE(parser.GetElementByAttribute<std::string>("root.parents", "id", "2")
                  .GetElementByAttribute<std::string>("child", "id", "1")
                  .ParseAttribute("string", "value", value_string));
  EXPECT_EQ("hoge5", value_string);

  double value_double;
  EXPECT_TRUE(parser.GetElementByAttribute<std::string>("root.parents", "id", "1")
                  .GetElementByAttribute<std::string>("child", "id", "2")
                  .ParseElement("double", value_double));
  EXPECT_FLOAT_EQ(5.0, value_double);

  int32_t value_int;
  EXPECT_TRUE(parser.GetElementByAttribute<std::string>("root.parents", "id", "2")
                  .GetElementByAttribute<std::string>("child", "id", "3")
                  .ParseElement(value_int));
  EXPECT_EQ(12, value_int);

  EXPECT_TRUE(parser.GetElementByAttribute<std::string>("root.parents", "id", "2")
                  .GetElementByAttribute<std::string>("child", "id", "3")
                  .ParseAttribute("value", value_int));
  EXPECT_EQ(11, value_int);
}

// Abnormal case for identifying element
TEST(XmlPropertyParserTest, GetElementByAttributeFailCase) {
  XmlPropertyParser parser("./config/xml_property_parser_normal.xml");

  // Specifying a non-existent element
  std::string value_string;
  EXPECT_FALSE(parser.GetElementByAttribute<std::string>("root.parents", "id", "3")
                   .GetElementByAttribute<std::string>("child", "id", "1")
                   .ParseAttribute("string", "value", value_string));

  // Specifying a non-existent element
  EXPECT_FALSE(parser.GetElementByAttribute<std::string>("root.parents", "id", "2")
                   .GetElementByAttribute<std::string>("child", "id", "5")
                   .ParseAttribute("string", "value", value_string));
}
}  // namespace tmc_interactive_teleop

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
