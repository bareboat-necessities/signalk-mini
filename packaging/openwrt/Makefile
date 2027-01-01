include $(TOPDIR)/rules.mk

PKG_NAME:=signalk-mini
PKG_VERSION:=0.4.0
PKG_RELEASE:=1
PKG_BUILD_PARALLEL:=1
PKG_LICENSE:=MIT
PKG_LICENSE_FILES:=LICENSE
PKG_BUILD_DEPENDS:=libconfig libevent2

include $(INCLUDE_DIR)/package.mk
include $(INCLUDE_DIR)/cmake.mk

define Package/signalk-mini
  SECTION:=net
  CATEGORY:=Network
  TITLE:=Signal K Mini server
  URL:=https://github.com/bareboat-necessities/signalk-mini
  DEPENDS:=+libstdcpp +libconfig +libevent2
endef

define Package/signalk-mini/conffiles
/etc/signalk-mini/signalk-mini.conf
endef

define Build/Prepare
	$(INSTALL_DIR) $(PKG_BUILD_DIR)
	$(CP) ./source/. $(PKG_BUILD_DIR)/
endef

CMAKE_OPTIONS += \
	-DSIGNALK_MINI_DAEMON=ON -DSIGNALK_MINI_EXAMPLE=OFF \
	-DSIGNALK_MINI_INSTRUMENTATION=none -DBUILD_TESTING=OFF \
	-DCMAKE_BUILD_TYPE=Release -DCMAKE_FIND_ROOT_PATH_MODE_PACKAGE=ONLY \
	-DFETCHCONTENT_FULLY_DISCONNECTED=ON \
	-DFETCHCONTENT_SOURCE_DIR_ARDUINOJSON=$(PKG_BUILD_DIR)/ArduinoJson

define Package/signalk-mini/install
	$(INSTALL_DIR) $(1)/usr/bin $(1)/etc/init.d $(1)/etc/signalk-mini $(1)/usr/share/doc/signalk-mini
	$(INSTALL_BIN) $(PKG_BUILD_DIR)/signalk-mini $(1)/usr/bin/
	$(INSTALL_BIN) ./signalk-mini.init $(1)/etc/init.d/signalk-mini
	$(INSTALL_CONF) ./source/examples/linux/signalk-mini.conf $(1)/etc/signalk-mini/
	$(INSTALL_DATA) ./source/ArduinoJson/LICENSE.txt $(1)/usr/share/doc/signalk-mini/ArduinoJson.txt
	$(INSTALL_DATA) ./source/modules/n2k/src/third_party/nmea2000/LICENSE $(1)/usr/share/doc/signalk-mini/NMEA2000.txt
	$(INSTALL_DATA) ./source/LICENSE ./source/docs/native.md $(1)/usr/share/doc/signalk-mini/
endef

$(eval $(call BuildPackage,signalk-mini))
