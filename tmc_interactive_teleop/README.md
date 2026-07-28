tmc_interactive_teleop
=============================

概要
=============================
* 自律性が低く、ユーザの入力に基づきインタラクティブにロボットを制御するための操縦機能
* 機能追加はpluginlibの仕組みで行い、コントロールグループ名と所属するコントロールプラグインを設定ファイルから読み込んで動作する
* 例えば、ロボットの昇降軸を操縦する場合、"linear_control"というコントロールグループ名に対し、「AbstractMarkerControlを継承したRobotLinearMarkerControl」、「AbstractJoystickControlを継承したRobotLinearJoystickControl」の2種類のプラグインを登録しておくことで、InteractiveMarkerとJoystickの2種類の入力方法で、昇降軸を操縦することができるようになる。

クラス
================

InteractiveTeleop
-----------------
* コントロールグループ名と所属するコントロールを管理し、ActivateやDeactivateを行うクラス

InteractiveTeleopNode
---------------------
* InteractiveTeleopの機能をノード化し、サービスで状態取得やActivate/Deactivate可能としたクラス

PluginLoader
---------------------
* InteractiveTeleopのプラグインをXML設定ファイルを基にロードするクラス
* InteractiveTeleopの仕様に依存

XmlPropertyParser
---------------------
* XML設定ファイルをパースするクラス
* InteractiveTeleopの仕様に非依存

AbstractMarker, AbstractMarkerControl, AbstractJoystickControl, AbstractOneTimeControl
--------------------------------------------------------------------------------------
* プラグインのインターフェース
* 詳細は後述

プラグインの種類
================

AbstractMarker
-------------------
* ロボットを制御するためのユーザ入力を受け付けるマーカの見た目を規定するクラス

AbstractMarkerControl
-------------------
* 前述したマーカへのユーザ入力に基づいて制御を行うクラス
* Activeなコントロールグループ内のAbstractMarkerControlのみ、visualization_msgs::InteractiveMarkerFeedback
　受信時にCallbackが呼ばれる
* Initialize時にAbstractMarkerを指定し、AbstractMarkerと１対１対応させる

AbstractJoystickControl
-------------------
* ジョイスティックからのsensor_msgs::Joy型のトピックを基に制御を行うクラス
* Activeなコントロールグループ内のAbstractJoystickControlのみ、sensor_msgs::Joy受信時に
　Callbackが呼ばれる

AbstractOneTimeControl
-------------------
* Activate, Deactivate時に一度だけ制御を行うクラス
* トピックの一回投げやサービスの一回呼び出しを想定

設定ファイル仕様
============================
### サンプル ###
    <?xml version="1.0"?>
    <interactive_teleop>
      <!-- HSR-Ant 昇降軸制御 -->
      <control_group name="hsr_ant_linear_control">
        <MarkerControl name="hsr_ant_linear_joint_marker_control"
    		       type="tmc_hsr_interactive_teleop_plugins::HsrAntJointMarkerControl" >
          <Marker name="hsr_ant_linear_control_marker"
    	          type="tmc_hsr_interactive_teleop_plugins::HsrAntLinearControlMarker" />
          <param>CARM/LINEAR</param>
        </MarkerControl>
        <JoystickControl name="hsr_ant_linear_joint_joystick_control"
    		         type="tmc_hsr_interactive_teleop_plugins::HsrAntJointJoystickControl" >
          <param>CARM/LINEAR</param>
        </JoystickControl>
      </control_group>

      <!-- HSR-Ant 昇降軸制御ON/OFFスイッチ -->
      <control_group name="hsr_ant_linear_switch">
        <MarkerControl name="hsr_ant_linear_switch_marker_control"
    		       type="tmc_hsr_interactive_teleop_plugins::HsrAntSwitchMarkerControl" >
          <Marker name="hsr_ant_linear_switch_marker"
                 type="tmc_hsr_interactive_teleop_plugins::HsrAntLinearSwitchMarker" >
            <param>CARM/LINEAR</param>
          </Marker>
          <param>hsr_ant_linear_control</param>
          <Menu>
            <Item>ON</Item>
            <Item>OFF</Item>
          </Menu>
        </MarkerControl>
      </control_group>
    </interactive_teleop>

### 仕様 ###
設定ファイルの仕様を上記例を基に説明する。

interactive_teleopタグ: ルートタグ
-----------------------
* 属性
  なし
* 要素
 要素名|数|必須 or オプション|概要
 ---|---|---|---
 control\_group| 1<= | 必須| コントロールグループの設定

control\_groupタグ: コントロールグループを規定
-----------------------
* 属性
 属性名|数|必須 or オプション|概要
 ---|---|---|---
 name| 1| 必須| コントロールグループ名

* 要素
 要素名|数|必須 or オプション|概要
 ---|---|---|---
 MarkerControl| 1<= | オプション| AbstractMarkerControlのプラグイン
 JoystickControl| 1<= | オプション| AbstractJoystickControlのプラグイン
 OneTimeControl| 1<= | オプション| AbstractOneTimeControlのプラグイン

MarkerControlタグ: AbstractMarkerControlのプラグイン設定
-----------------------
* 属性
 属性名|数|必須 or オプション|概要
 ---|---|---|---
 name| 1| 必須| プラグイン名
 type| 1| 必須| プラグインのクラス名

* 要素
 要素名|数|必須 or オプション|概要
 ---|---|---|---
 Marker| 1| 必須| AbstractMarkerプラグイン
 Menu| 1| オプション| クリック時にメニュー表示
 param| 1<= | オプション| プラグインに渡すパラメータ

Markerタグ: AbstractMarkerのプラグイン設定
-----------------------
* 属性
 属性名|数|必須 or オプション|概要
 ---|---|---|---
 type| 1| 必須| マーカ名
 type| 1| 必須| プラグインのクラス名

* 要素
 要素名|数|必須 or オプション|概要
 ---|---|---|---
 param| 1<= | オプション| マーカーに渡すパラメータ

Menuタグ: InteractiveMarkerクリック時のメニュー表示設定
-----------------------
* 属性
  なし

* 要素
 要素名|数|必須 or オプション|概要
 ---|---|---|---
 Item| 1<= | 必須| メニューに表示するカラム名

JoystickControlタグ: AbstractJoystickControlのプラグイン設定
-----------------------
* 属性
 属性名|数|必須 or オプション|概要
 ---|---|---|---
 name| 1| 必須| プラグイン名
 type| 1| 必須| プラグインのクラス名

* 要素
 要素名|数|必須 or オプション|概要
 ---|---|---|---
 param| 1<= | オプション| プラグインに渡すパラメータ

OneTimeControlタグ: AbstractOneTimeControlのプラグイン設定
-----------------------
* 属性
 属性名|数|必須 or オプション|概要
 ---|---|---|---
 name| 1| 必須| プラグイン名
 type| 1| 必須| プラグインのクラス名

* 要素
 要素名|数|必須 or オプション|概要
 ---|---|---|---
 param| 1<= | オプション| プラグインに渡すパラメータ

インターフェース
================
### 購読するトピック ###
* sensor\_msgs/Joy : "~default\_joystick\_topic" : ジョイスティック入力
* visualization\_msgs/InteractiveMarkerFeedback : "~feedback" : インタラクティブマーカのフィードバック

### 利用するサービス ###
なし

### 発行するトピック ###
* visualization\_msgs/InteractiveMarkerUpdate : "~update" : インタラクティブマーカのアップデート
* tmc\_interactive\_teleop/ControlGroupStates : "~control\_group\_states" : 状態が更新された時のコントロールグループの全状態

### 提供するサービス ###
* tmc\_interactive\_teleop/SwitchControlGroup : "switch\_control\_group" :
コントロールグループの状態を変更する

* tmc\_interactive\_teleop/listControlGroup : "list\_control\_group" :
コントロールグループの状態を取得する

* tmc\_interactive\_teleop/Reset : "reset" :
全コントロールグループの状態を無効化する

### パラメータ ###
* "~config\_file\_name" : コントロールグループの設定ファイル名
* "~init\_active\_control\_group\_names" : 起動時にActiveにするコントロールグループ名

テスト
============================

interactive_teleop_node-test.cpp
--------------------------------
* SwitchControlGroupサービス 正常系、異常系テスト
* ListControlGroupサービス 正常系、異常系テスト

interactive_teleop-test.cpp
---------------------------
* コントロールの追加 正常系、異常系テスト
* コントロールの消去 正常系テスト
* コントロールの存在確認 正常系テスト
* コントロールのActivate, Deactivate, Toggle 正常系、異常系テスト
* 正しくプラグインがActivateされていることのテスト

plugin_loader-test.cpp
----------------------
* クラス生成 異常系テスト
* コントロールグループの読込み 正常系、異常系テスト
* プラグイン読込み 正常系、異常系テスト

xml_property_parser-test.cpp
----------------------------
* 要素値の読込み 正常系、異常系テスト
* 属性値の読込み 正常系、異常系テスト
* 子要素値の複数読込み 正常系、異常系テスト
* 子属性値の複数読込み 正常系、異常系テスト
* 要素を属性値を基に特定し、その要素値・属性値を読込み 正常系、異常系テスト
