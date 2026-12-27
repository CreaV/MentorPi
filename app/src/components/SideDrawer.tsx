import React, { useEffect, useRef } from 'react';
import {
  Animated,
  BackHandler,
  KeyboardAvoidingView,
  Platform,
  Pressable,
  ScrollView,
  StyleSheet,
  Text,
  useWindowDimensions,
  View,
} from 'react-native';
import { useSafeAreaInsets } from 'react-native-safe-area-context';
import { Ionicons } from '@expo/vector-icons';
import { useRobotStore } from '../store/useRobotStore';
import type { DrawerTab } from '../types/app';
import { THEME } from '../theme';
import { ModesMapsTab } from './drawer/ModesMapsTab';
import { NavWaypointsTab } from './drawer/NavWaypointsTab';
import { PrimitivesTab } from './drawer/PrimitivesTab';
import { SystemHealthTab } from './drawer/SystemHealthTab';
import { ConnectionTab } from './drawer/ConnectionTab';

const TABS: Array<{ key: DrawerTab; label: string; icon: keyof typeof Ionicons.glyphMap }> = [
  { key: 'modes', label: '模式', icon: 'map-outline' },
  { key: 'nav', label: '导航', icon: 'flag-outline' },
  { key: 'primitives', label: '动作', icon: 'navigate-outline' },
  { key: 'health', label: '健康', icon: 'pulse-outline' },
  { key: 'connection', label: '连接', icon: 'wifi-outline' },
];

export const SideDrawer: React.FC = () => {
  const insets = useSafeAreaInsets();
  const { width: screenWidth } = useWindowDimensions();

  const drawerOpen = useRobotStore((s) => s.drawerOpen);
  const drawerTab = useRobotStore((s) => s.drawerTab);
  const closeDrawer = useRobotStore((s) => s.closeDrawer);
  const setDrawerTab = useRobotStore((s) => s.setDrawerTab);

  const drawerWidth = Math.min(380, Math.max(304, Math.round(screenWidth * 0.48)));
  const slideAnim = useRef(new Animated.Value(drawerWidth)).current;
  const fadeAnim = useRef(new Animated.Value(0)).current;

  useEffect(() => {
    if (drawerOpen) {
      slideAnim.setValue(drawerWidth);
      fadeAnim.setValue(0);
      Animated.parallel([
        Animated.timing(slideAnim, {
          toValue: 0,
          duration: 210,
          useNativeDriver: true,
        }),
        Animated.timing(fadeAnim, {
          toValue: 1,
          duration: 210,
          useNativeDriver: true,
        }),
      ]).start();
    }
  }, [drawerOpen, drawerWidth, slideAnim, fadeAnim]);

  useEffect(() => {
    if (!drawerOpen || Platform.OS !== 'android') return undefined;
    const sub = BackHandler.addEventListener('hardwareBackPress', () => {
      closeDrawer();
      return true;
    });
    return () => sub.remove();
  }, [drawerOpen, closeDrawer]);

  if (!drawerOpen) {
    return null;
  }

  return (
    <View style={styles.overlay}>
      {/* Dark backdrop tap-to-close */}
      <Animated.View style={[styles.backdrop, { opacity: fadeAnim }]}>
        <Pressable style={StyleSheet.absoluteFill} onPress={closeDrawer} />
      </Animated.View>

      {/* Slide-in right drawer panel */}
      <Animated.View
        style={[
          styles.drawer,
          {
            width: drawerWidth + insets.right,
            paddingRight: insets.right,
            paddingTop: Math.max(insets.top, 8),
            paddingBottom: Math.max(insets.bottom, 8),
            transform: [{ translateX: slideAnim }],
          },
        ]}
      >
        <KeyboardAvoidingView
          style={styles.keyboardWrap}
          behavior={Platform.OS === 'ios' ? 'padding' : undefined}
        >
          {/* Drawer Header */}
          <View style={styles.header}>
            <View style={styles.headerTitleGroup}>
              <Ionicons name="options-outline" size={16} color={THEME.accent} />
              <Text style={styles.headerTitle}>控制面板</Text>
            </View>
            <Pressable
              onPress={closeDrawer}
              hitSlop={10}
              style={({ pressed }) => [styles.closeBtn, pressed && styles.pressed]}
            >
              <Ionicons name="close" size={18} color={THEME.text} />
            </Pressable>
          </View>

          {/* 5-Tab Bar */}
          <View style={styles.tabBar}>
            {TABS.map((tab) => {
              const active = drawerTab === tab.key;
              return (
                <Pressable
                  key={tab.key}
                  onPress={() => setDrawerTab(tab.key)}
                  style={[styles.tabItem, active && styles.tabItemActive]}
                >
                  <Ionicons
                    name={tab.icon}
                    size={14}
                    color={active ? THEME.accent : THEME.textSecondary}
                  />
                  <Text style={[styles.tabLabel, active && styles.tabLabelActive]} numberOfLines={1}>
                    {tab.label}
                  </Text>
                </Pressable>
              );
            })}
          </View>

          {/* Scrollable Tab Body */}
          <ScrollView
            style={styles.bodyScroll}
            contentContainerStyle={styles.bodyContent}
            keyboardShouldPersistTaps="handled"
            showsVerticalScrollIndicator={false}
          >
            {drawerTab === 'modes' ? <ModesMapsTab /> : null}
            {drawerTab === 'nav' ? <NavWaypointsTab /> : null}
            {drawerTab === 'primitives' ? <PrimitivesTab /> : null}
            {drawerTab === 'health' ? <SystemHealthTab /> : null}
            {drawerTab === 'connection' ? <ConnectionTab /> : null}
          </ScrollView>
        </KeyboardAvoidingView>
      </Animated.View>
    </View>
  );
};

const styles = StyleSheet.create({
  overlay: {
    ...StyleSheet.absoluteFill,
    zIndex: 40,
    flexDirection: 'row',
    justifyContent: 'flex-end',
  },
  backdrop: {
    ...StyleSheet.absoluteFill,
    backgroundColor: 'rgba(2, 6, 12, 0.56)',
  },
  drawer: {
    height: '100%',
    backgroundColor: THEME.bgDrawer,
    borderLeftWidth: 1,
    borderLeftColor: THEME.borderStrong,
    shadowColor: '#000000',
    shadowOffset: { width: -6, height: 0 },
    shadowOpacity: 0.45,
    shadowRadius: 16,
    elevation: 16,
  },
  keyboardWrap: {
    flex: 1,
  },
  header: {
    flexDirection: 'row',
    alignItems: 'center',
    justifyContent: 'space-between',
    paddingHorizontal: 14,
    paddingBottom: 8,
    borderBottomWidth: 1,
    borderBottomColor: THEME.border,
  },
  headerTitleGroup: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: 7,
  },
  headerTitle: {
    color: THEME.text,
    fontSize: 14,
    fontWeight: '800',
    letterSpacing: 0.4,
  },
  closeBtn: {
    width: 30,
    height: 30,
    borderRadius: THEME.radiusSm,
    backgroundColor: 'rgba(30, 41, 59, 0.8)',
    borderWidth: 1,
    borderColor: THEME.border,
    alignItems: 'center',
    justifyContent: 'center',
  },
  tabBar: {
    flexDirection: 'row',
    paddingHorizontal: 10,
    paddingVertical: 8,
    gap: 5,
    borderBottomWidth: 1,
    borderBottomColor: THEME.border,
  },
  tabItem: {
    flex: 1,
    alignItems: 'center',
    justifyContent: 'center',
    gap: 3,
    paddingVertical: 6,
    paddingHorizontal: 4,
    borderRadius: THEME.radiusSm,
    backgroundColor: 'rgba(15, 23, 42, 0.65)',
    borderWidth: 1,
    borderColor: 'transparent',
  },
  tabItemActive: {
    backgroundColor: THEME.accentDim,
    borderColor: `${THEME.accent}88`,
  },
  tabLabel: {
    color: THEME.textSecondary,
    fontSize: 10,
    fontWeight: '600',
  },
  tabLabelActive: {
    color: THEME.accent,
    fontWeight: '700',
  },
  bodyScroll: {
    flex: 1,
  },
  bodyContent: {
    paddingHorizontal: 12,
    paddingTop: 12,
  },
  pressed: {
    opacity: 0.72,
  },
});
