/*=========== ***doc description @ yyp*** ===========
This is part of Nabo (Naughty Boy, 小炮), an open project for the control of biped robot, 
Copyright (C) 2024 YYP, Shanghai Jiao Tong University, under MIT License.
Feel free to use in any purpose, and cite Nabo or 小炮 in any style, to contribut to the advancement of the community.
<https://github.com/tryingfly/nabo>
<https://www.zhihu.com/column/c_1746480685987373057>

对于不连续数据结构, 继承baseStruct, 手动处理数据结构
=====================================================*/
#pragma once
#include <vector>
#include <string.h>

namespace Data
{
	using namespace std;

	// 当数据结构不连续或存在浅拷贝风险, 可继承此数据结构手动指定数据指针
	// ①会被interface继承；②会被dc的shmBaseDataStruct继承, 添加shm后再被dc继承
	struct baseDataStruct
	{
		virtual int getDataSize() final { return dataSizePrivate; }
		virtual void data2buf(char *buf) final;
		virtual void buf2data(char *buf) final;
		virtual vector<int> &getDataSizes() final { return sizes; }
		virtual vector<void *> &getDatas() final { return datas; }

	protected:
		virtual int calSize(const int &mark) final; // mark可以随便写, 仅用于输出报错, 因此别重复
		vector<void *> datas;
		vector<int> sizes;
		int dataSizePrivate;
	};
	// ===============================================

} // namespace
