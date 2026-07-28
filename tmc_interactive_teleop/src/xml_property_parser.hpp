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
/// @author   Kiyohiro Sogen
#ifndef TMC_INTERACTIVE_TELEOP_XML_PROPERTY_PARSER_HPP_
#define TMC_INTERACTIVE_TELEOP_XML_PROPERTY_PARSER_HPP_

#include <string>
#include <utility>
#include <vector>
#include <boost/foreach.hpp>
#include <boost/property_tree/ptree.hpp>
#include <boost/property_tree/xml_parser.hpp>
#include <boost/shared_ptr.hpp>

namespace tmc_interactive_teleop {

/// @class XmlPropertyParser
/// @brief Parse the configuration file in XML format
class XmlPropertyParser {
 public:
  typedef boost::shared_ptr<XmlPropertyParser> Ptr;

  /// @brief Constructor
  /// @param [in] file_name XML file name
  explicit XmlPropertyParser(const std::string& file_name) {
    boost::property_tree::read_xml(file_name, property_tree_);
  }

  ~XmlPropertyParser() {}

  /// @brief Read the value of the element specified by the path
  /// @param [in] path_to_element Path to the element
  /// @param [out] dst_value Value
  /// @return true: Success false: Failure
  /// @note
  /// @code
  /// <parent>
  ///   <child>hoge</child>
  /// </parent>
  /// @endcode
  /// For the above XML (example.xml), "hoge" can be read as follows
  /// @code
  /// XmlPropertyParser parser(example.xml);
  /// std::string value;
  /// parser.ParseElement("parent.child", value);
  /// @endcode
  /// @note If multiple elements with the same name exist at the same level, which element is selected is undefined
  template <class ValueType>
  bool ParseElement(const std::string& path_to_element, ValueType& dst_value) const {
    if (path_to_element.empty()) {
      if (boost::optional<ValueType> value = property_tree_.get_value_optional<ValueType>()) {
        dst_value = value.get();
      } else {
        return false;
      }
    } else {
      if (boost::optional<ValueType> value = property_tree_.get_optional<ValueType>(path_to_element)) {
        dst_value = value.get();
      } else {
        return false;
      }
    }
    return true;
  }

  /// @brief Read the element value
  /// @param [out] dst_value Value
  /// @return true: Success false: Failure
  /// @note
  /// @code
  /// <parent>
  ///   <child name="Mike" >older</child>
  ///   <child name="Peter" >younger</child>
  /// </parent>
  /// @endcode
  /// For the above XML (example.xml), "younger" can be read as follows
  /// @code
  /// XmlPropertyParser parser(example.xml);
  /// std::string value;
  /// parser.GetElementByAttribute("parent.child", "name", "Peter")
  ///     .ParseElement(value);
  /// @endcode
  template <class ValueType>
  bool ParseElement(ValueType& dst_value) const {
    if (boost::optional<ValueType> value = property_tree_.get_value_optional<ValueType>()) {
      dst_value = value.get();
    } else {
      return false;
    }
    return true;
  }

  /// @brief Read the attribute value specified by the path
  /// @param [in] path_to_element Path to the element
  /// @param [in] attribute Attribute name
  /// @param [out] dst_value Value
  /// @return true: Success false: Failure
  /// @note
  /// @code
  /// <parent>
  ///   <child attr="hogehoge" >hoge</child>
  /// </parent>
  /// @endcode
  /// For the above XML (example.xml), "hogehoge" can be read as follows
  /// @code
  /// XmlPropertyParser parser(example.xml);
  /// std::string value;
  /// parser.ParseAttribute("parent.child", "attr", value);
  /// @endcode
  /// @note If multiple elements with the same name exist at the same level, which element is selected is undefined
  template <class ValueType>
  bool ParseAttribute(const std::string& path_to_element, const std::string& attribute, ValueType& dst_value) const {
    std::string path;
    if (path_to_element.empty()) {
      path = "<xmlattr>." + attribute;
    } else {
      path = path_to_element + ".<xmlattr>." + attribute;
    }
    if (boost::optional<ValueType> value = property_tree_.get_optional<ValueType>(path)) {
      dst_value = value.get();
    } else {
      return false;
    }
    return true;
  }

  /// @brief Read the attribute value
  /// @param [in] attribute Attribute name
  /// @param [out] dst_value Value
  /// @return true: Success false: Failure
  /// @note
  /// @code
  /// <parent>
  ///   <child name="Mike" attr="20">older</child>
  ///   <child name="Peter" attr="19">younger</child>
  /// </parent>
  /// @endcode
  /// For the above XML (example.xml), "19" can be read as follows
  /// @code
  /// XmlPropertyParser parser(example.xml);
  /// int32_t value = 0;
  /// parser.GetElementByAttribute("parent.child", "name", "Peter")
  ///     .ParseAttribute("attr", value);
  /// @endcode
  template <class ValueType>
  bool ParseAttribute(const std::string& attribute, ValueType& dst_value) const {
    return ParseAttribute(std::string(), attribute, dst_value);
  }

  /// @brief Read the child element value specified by the path
  /// @param [in] path_to_parent_element Path to the parent element
  /// @param [in] child_element Child element name
  /// @param [out] dst_value Value
  /// @return true: Success false: Failure
  /// @note
  /// @code
  /// <parent>
  ///   <child>
  ///     <grandchild>hoge1</grandchild>
  ///     <grandchild>hoge2</grandchild>
  ///     <grandchild>hoge3</grandchild>
  ///   </child>
  /// </parent>
  /// @endcode
  /// For the above XML (example.xml), {"hoge1", "hoge2", "hoge3"} can be
  /// read as follows
  /// @code
  /// XmlPropertyParser parser(example.xml);
  /// std::vector<std::string> values;
  /// parser.ParseChildElements("parent.child", "grandchild", values);
  /// @endcode
  /// @note If multiple elements with the same name exist at the same level, which element is selected is undefined
  template <class ValueType>
  bool ParseChildElements(const std::string& path_to_parent_element, const std::string& child_element,
                          std::vector<ValueType>& dst_values) const {
    dst_values.clear();

    // Process if child elements exist
    if (property_tree_.get_child_optional(path_to_parent_element)) {
      BOOST_FOREACH (const boost::property_tree::ptree::value_type& child,
                     property_tree_.get_child(path_to_parent_element)) {
        if (child.first.data() == child_element) {
          if (boost::optional<ValueType> value = child.second.get_value_optional<ValueType>()) {
            dst_values.push_back(value.get());
          } else {
            // Element value is invalid or does not exist
            return false;
          }
        }
      }
    }

    return !dst_values.empty();
  }

  /// @brief Read the child element value
  /// @param [in] child_element Child element name
  /// @param [out] dst_value Value
  /// @return true: Success false: Failure
  /// @note
  /// @code
  /// <parent>
  ///   <child name="Mike">
  ///     <grandchild>hoge1</grandchild>
  ///     <grandchild>hoge2</grandchild>
  ///     <grandchild>hoge3</grandchild>
  ///   </child>
  ///   <child name="Peter">
  ///     <grandchild>hoge4</grandchild>
  ///     <grandchild>hoge5</grandchild>
  ///   </child>
  /// </parent>
  /// @endcode
  /// For the above XML (example.xml), {"hoge4", "hoge5"} can be read as follows
  /// @code
  /// XmlPropertyParser parser(example.xml);
  /// std::vector<std::string> values;
  /// parser.GetElementByAttribute("parent.child", "name", "Peter")
  ///     .ParseChildElements("grandchild", values);
  /// @endcode
  template <class ValueType>
  bool ParseChildElements(const std::string& child_element, std::vector<ValueType>& dst_values) const {
    return ParseChildElements(std::string(), child_element, dst_values);
  }

  /// @brief Read the child attribute value specified by the path
  /// @param [in] path_to_parent_element Path to the parent element
  /// @param [in] child_element Child element name
  /// @param [in] attribute Attribute name
  /// @param [out] dst_value Value
  /// @return true: Success false: Failure
  /// @note
  /// @code
  /// <parent>
  ///   <child>
  ///     <grandchild attr="one" >hoge1</grandchild>
  ///     <grandchild attr="two" >hoge2</grandchild>
  ///     <grandchild attr="three" >hoge3</grandchild>
  ///   </child>
  /// </parent>
  /// @endcode
  /// For the above XML (example.xml), {"one", "two", "three"} can be read as follows
  /// @code
  /// XmlPropertyParser parser(example.xml);
  /// std::vector<std::string> values;
  /// parser.ParseChildElements("parent.child", "grandchild", "attr", values);
  /// @endcode
  /// @note If any child element does not have the "attribute" attribute, it will return false
  /// @note If multiple elements with the same name exist at the same level, which element is selected is undefined
  template <class ValueType>
  bool ParseChildAttributes(const std::string& path_to_parent_element, const std::string& child_element,
                            const std::string& attribute, std::vector<ValueType>& dst_values) const {
    dst_values.clear();

    // Process if child elements exist
    if (property_tree_.get_child_optional(path_to_parent_element)) {
      BOOST_FOREACH (const boost::property_tree::ptree::value_type& child,
                     property_tree_.get_child(path_to_parent_element)) {
        if (child.first.data() == child_element) {
          if (boost::optional<ValueType> value = child.second.get_optional<ValueType>("<xmlattr>." + attribute)) {
            dst_values.push_back(value.get());
          } else {
            // Attribute value is invalid or does not exist
            return false;
          }
        }
      }
    }

    return !dst_values.empty();
  }

  /// @brief Read the child attribute value
  /// @param [in] child_element Child element name
  /// @param [in] attribute Attribute name
  /// @param [out] dst_value Value
  /// @return true: Success false: Failure
  /// @note
  /// @code
  /// <parent>
  ///   <child name="Mike">
  ///     <grandchild>hoge1</grandchild>
  ///     <grandchild>hoge2</grandchild>
  ///     <grandchild>hoge3</grandchild>
  ///   </child>
  ///   <child name="Peter">
  ///     <grandchild attr="first">hoge4</grandchild>
  ///     <grandchild attr="second">hoge5</grandchild>
  ///   </child>
  /// </parent>
  /// @endcode
  /// For the above XML (example.xml), {"first", "second"} can be read as follows
  /// @code
  /// XmlPropertyParser parser(example.xml);
  /// std::vector<std::string> values;
  /// parser.GetElementByAttribute("parent.child", "name", "Peter")
  ///     .ParseChildElements("grandchild", "attr", values);
  /// @endcode
  /// @note If any child element does not have the "attribute" attribute, it will return false
  template <class ValueType>
  bool ParseChildAttributes(const std::string& child_element, const std::string& attribute,
                            std::vector<ValueType>& dst_values) const {
    return ParseChildAttributes(std::string(), child_element, attribute, dst_values);
  }

  /// @brief Extract elements with matching attribute values
  /// @param [in] path_to_element Path to the element
  /// @param [in] attribute Attribute name
  /// @param [in] attribute_value Attribute value
  /// @return Parser rooted at the element with matching attribute value
  /// @note
  /// @code
  /// <parent>
  ///   <child name="Mike">
  ///     <grandchild>Joe</grandchild>
  ///   </child>
  ///   <child name="Peter">
  ///     <grandchild>Dave</grandchild>
  ///   </child>
  /// </parent>
  /// @endcode
  /// For the above XML (example.xml), it is undefined whether Joe or Dave will be output
  /// @code
  /// XmlPropertyParser parser(example.xml);
  /// std::string value;
  /// // value == Joe or Dave undefined
  /// parser.ParseElement("parent.child.grandchild", value);
  /// @endcode
  /// Even if multiple elements with the same name exist at the same level, the element can be identified
  /// @code
  /// XmlPropertyParser parser(example.xml);
  /// std::string value;
  /// // value == Dave
  /// parser.GetElementByAttribute("parent.child", "name", "Peter")
  ///     .ParseElement(value);
  /// @endcode
  template <class ValueType>
  XmlPropertyParser GetElementByAttribute(const std::string& path_to_element, const std::string& attribute,
                                          const ValueType& attribute_value) {
    if (boost::optional<const boost::property_tree::ptree&> sub_tree =
            ExtractSubTree_<ValueType>(path_to_element, attribute, attribute_value)) {
      return XmlPropertyParser(sub_tree.get());
    }
    return XmlPropertyParser(boost::property_tree::ptree());
  }

 private:
  /// @brief Constructor
  /// @param [in] sub_tree Subtree
  explicit XmlPropertyParser(const boost::property_tree::ptree& sub_tree) : property_tree_(sub_tree) {}

  /// @brief Extract the subtree below the element with matching attribute values
  /// @param [in] path_to_element Path to the element
  /// @param [in] attribute Attribute
  /// @param [in] attribute_value Attribute value
  /// @return Subtree below the element with matching attribute values
  template <class ValueType>
  boost::optional<const boost::property_tree::ptree&> ExtractSubTree_(const std::string& path_to_element,
                                                                      const std::string& attribute,
                                                                      const ValueType& attribute_value) {
    // Separate "root.parent.child" into path="root.parent", target_element="child"
    std::string::size_type index_find = path_to_element.find_last_of(".");
    std::string target_element;
    std::string path;
    if (index_find == std::string::npos) {
      target_element = path_to_element;
    } else {
      target_element = path_to_element.substr(index_find + 1);
      path = path_to_element.substr(0, index_find);
    }

    // Process if the parent element tree specified by the path can be extracted
    if (boost::optional<boost::property_tree::ptree&> sub_tree = property_tree_.get_child_optional(path)) {
      // Extract multiple elements
      std::pair<boost::property_tree::ptree::const_assoc_iterator, boost::property_tree::ptree::const_assoc_iterator>
          elements = sub_tree.get().equal_range(target_element);

      for (boost::property_tree::ptree::const_assoc_iterator it_element = elements.first; it_element != elements.second;
           ++it_element) {
        if (attribute_value == it_element->second.get_optional<ValueType>("<xmlattr>." + attribute)) {
          return it_element->second;
        }
      }
    }
    return boost::optional<const boost::property_tree::ptree&>();
  }

  /// XML tree structure
  boost::property_tree::ptree property_tree_;
};

}  // namespace tmc_interactive_teleop

#endif  // TMC_INTERACTIVE_TELEOP_XML_PROPERTY_PARSER_HPP_
